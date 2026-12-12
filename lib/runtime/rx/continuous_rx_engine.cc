// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Continuous blind-acquire / periodic-lock receive engine.
 *
 * The streaming loop, acquisition frontend, lock feedback and bounded worker
 * pool were lifted verbatim from apps/openuwb_rx/live_rx_session.cc.  The app
 * keeps only CLI parsing and the console formatter; the radar engine reuses
 * the same loop with a stats/CIR sink.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>

#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/phy/hrp/tx/pulse.h>
#include <openuwb/runtime/core/bounded_slot_pool.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include "acq_snapshot_worker.h"
#include <openuwb/runtime/rx/timed_uhd_rx_source.h>
#include "rx_stream_assembly.h"
#include <openuwb/runtime/rx/rx_trace.h>
#include <openuwb/runtime/rx/rx_worker_pool.h>
#include "rx_window_submission_tracker.h"
#include <openuwb/runtime/rx/lock_feedback_queue.h>
#include <openuwb/runtime/rx/replay_rx_stream_source.h>
#include <openuwb/runtime/rx/timed_replay_source.h>
#include <openuwb/support/simd_config.h>
#include <openuwb/support/timing.h>

#include <algorithm>
#include <array>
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

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace runtime { namespace rx {

using openuwb::runtime::rx::PacketProcessingResult;
using openuwb::runtime::rx::PacketRequest;
using openuwb::runtime::rx::PacketSicOptions;
using openuwb::runtime::rx::verify_packet_crc;

// The X420 capture can have a large DC offset on either component. Estimate
// each median from a uniformly spaced subset so sparse pulses don't train it.
void remove_rx_dc(std::complex<int16_t>* samples, size_t count)
{
    std::array<int16_t, 128> real{};
    std::array<int16_t, 128> imag{};
    const size_t n = std::min(count, real.size());
    for (size_t i = 0; i < n; ++i) {
        const auto iq = samples[i * count / n];
        real[i] = iq.real();
        imag[i] = iq.imag();
    }
    const size_t mid = n / 2;
    std::nth_element(real.begin(), real.begin() + mid, real.begin() + n);
    std::nth_element(imag.begin(), imag.begin() + mid, imag.begin() + n);
    const int16_t dc_i = real[mid];
    const int16_t dc_q = imag[mid];
    if (dc_i == 0 && dc_q == 0)
        return;

    size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
    const auto dc = _mm256_blend_epi16(_mm256_set1_epi16(dc_i),
                                       _mm256_set1_epi16(dc_q), 0xaa);
    for (; i + 8 <= count; i += 8) {
        auto* p = reinterpret_cast<__m256i*>(samples + i);
        _mm256_storeu_si256(p, _mm256_subs_epi16(_mm256_loadu_si256(p), dc));
    }
#endif
    for (; i < count; ++i) {
        samples[i] = {
            static_cast<int16_t>(std::clamp(int(samples[i].real()) - dc_i, -32768, 32767)),
            static_cast<int16_t>(std::clamp(int(samples[i].imag()) - dc_q, -32768, 32767)),
        };
    }
}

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
    size_t window_capacity, size_t locked_roi, size_t resampler_taps,
    size_t sync_repetitions, size_t sfd_symbols, size_t max_psdu_bytes,
    double native_sample_rate_hz, size_t stage2_taps)
{
    if (sync_repetitions == 0 || sfd_symbols == 0 || max_psdu_bytes == 0 ||
        !std::isfinite(native_sample_rate_hz) || native_sample_rate_hz <= 0.0) {
        return support::Result<LiveRxGeometry>::Err(
            support::ErrorCode::InvalidArgument,
            "invalid live RX frame/rate geometry parameters");
    }
    const double rate_ratio = native_sample_rate_hz / 998.4e6;
    const size_t work_span = openuwb::hrp::tx::packet_samples_998p4(
        sync_repetitions, sfd_symbols, max_psdu_bytes);
    const size_t native_span =
        size_t(std::llround(double(work_span) * rate_ratio)) + 1024;
    if (pre_guard + native_span + post_guard > window_capacity)
        return support::Result<LiveRxGeometry>::Err(
            support::ErrorCode::InvalidArgument,
            "target window geometry exceeds the job buffer");

    const size_t locked_roi_native =
        size_t(std::llround(double(locked_roi) * rate_ratio));
    size_t resampler_delay_native = 0;
    if (stage2_taps != 0 && resampler_taps != 0) {
        resampler_delay_native = size_t(std::ceil(
            dsp::Resampler1250To998p4::work_delay(resampler_taps, stage2_taps) * rate_ratio));
    } else if (resampler_taps != 0) {
        resampler_delay_native = size_t(std::llround(
            0.5 * double(resampler_taps - 1) * rate_ratio));
    }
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
    size_t window_capacity, size_t locked_roi, size_t resampler_taps,
    size_t sync_repetitions, size_t sfd_symbols, size_t max_psdu_bytes,
    double native_sample_rate_hz, size_t stage2_taps)
{
    auto result = try_validate_live_rx_geometry(
        pre_guard, locked_pre_guard, post_guard, window_capacity,
        locked_roi, resampler_taps, sync_repetitions, sfd_symbols,
        max_psdu_bytes, native_sample_rate_hz, stage2_taps);
    if (!result)
        throw std::runtime_error(result.error().message);
    return result.value();
}

namespace {

using steady_clock = std::chrono::steady_clock;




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
    const bool is_1250 = support::classify_native_rate(fs) == support::NativeRateProfile::Rate1250M;
    if ((cfg_.timed_live_uhd && (!cfg_.timed_mode || !is_1250 || !cfg_.replay_file.empty() ||
                                cfg_.tone_enable)) ||
        (cfg_.timed_mode && cfg_.replay_file.empty() && !cfg_.timed_live_uhd && !custom_source))
        throw std::runtime_error("invalid timed live RX mode");
    if (is_1250 &&
        ((cfg_.timed_mode && !cfg_.timed_live_uhd) || cfg_.sic_options.enabled || cfg_.resampler_taps.empty() ||
         cfg_.resampler_stage2_taps.empty()))
        throw std::runtime_error("1250 MS/s requires continuous RX, two-stage taps and SIC off");

    const size_t block = cfg_.block_samples;
    const size_t window = cfg_.window_capacity;
    const size_t history_size = cfg_.history_size;
    const size_t pre_guard = cfg_.pre_guard;
    const size_t post_guard = cfg_.post_guard;

    if (cfg_.history_size == 0 || (history_size & (history_size - 1)) != 0)
        throw std::runtime_error("ContinuousRxEngine history_size must be a power of two");
    if (cfg_.window_capacity == 0 || cfg_.block_samples == 0)
        throw std::runtime_error("ContinuousRxEngine window/block must be non-zero");

    // Shared stream assembly (Stage C3b): custom/replay/timed/UHD selection
    // plus the fixed-tone decorator live in rx_stream_assembly.cc.
    std::unique_ptr<radio::IRxStreamSource> source_owner;
    runtime::rx::FixedToneCancelSc16Source* decorator = nullptr;
    TimedReplaySc16Source* timed = nullptr;
    radio::IRxStreamSource* src = nullptr;
    {
        RxStreamAssemblyParams params;
        params.custom_source = std::move(custom_source);
        params.kind = cfg_.replay_file.empty()
            ? RxAssemblyKind::UhdDevice
            : (cfg_.timed_mode ? RxAssemblyKind::TimedReplay
                               : RxAssemblyKind::Replay);
        if (cfg_.timed_live_uhd) params.kind = RxAssemblyKind::TimedUhd;
        params.acquire_ms = cfg_.timed_acquire_burst_ms;
        params.replay_file = cfg_.replay_file;
        params.native_rate_hz = fs;
        params.paced_replay = cfg_.paced_replay;
        params.uhd = cfg_.uhd;
        cfg_.timed_plan.sample_rate = fs;
        params.timed_plan = cfg_.timed_plan;
        params.tone_enable = cfg_.tone_enable;
        params.tone_frequency_hz = cfg_.tone_frequency_hz;
        params.tone_period_s = cfg_.tone_period_s;
        params.tone_training_s = cfg_.tone_training_s;
        params.tone_block_samples = block;
        params.tone_queue_blocks = cfg_.tone_raw_blocks;
        auto assembled = assemble_rx_stream(std::move(params));
        if (!assembled)
            throw std::runtime_error(assembled.error().message);
        auto& assembly = assembled.value();
        decorator = assembly.tone_source;
        timed = assembly.timed_source;
        source_owner = std::move(assembly.source);
        src = source_owner.get();
    }

    auto* live = dynamic_cast<TimedUhdRxStreamSource*>(src);
    if (bool(live) != cfg_.timed_live_uhd)
        throw std::runtime_error("timed source mode mismatch");
    const bool tone_window = cfg_.tone_window_policy;
    uint64_t stream_samples = 0;
    const auto source_stats = [&]() -> runtime::rx::FixedToneCancelStats {
        if (decorator)
            return decorator->stats();
        runtime::rx::FixedToneCancelStats z{};
        z.source_samples = uint64_t(timed ? timed->delivered_samples() : stream_samples);
        return z;
    };
    const auto emit_tone_messages = [&]() {
        if (cfg_.timed_mode)
            sink.info("TONE_CANCEL disabled reason=timed_burst_training_unscheduled");
        else if (!cfg_.tone_enable)
            sink.info("TONE_CANCEL disabled reason=operator_off");
    };

    // ---- frontend --------------------------------------------------------
    MirroredSc16Ring ring(history_size, window);
    std::vector<std::complex<int16_t>> incoming(block);
    using Sample = std::complex<int16_t>;
    std::vector<Sample> discard((cfg_.locked_idle_discard || cfg_.async_acquire_snapshot) ? block+16 : 0);
    void* storage = discard.data();
    size_t bytes = discard.size()*sizeof(Sample);
    auto* discard_buf = discard.empty() ? nullptr :
        static_cast<Sample*>(std::align(64, block*sizeof(Sample), storage, bytes));
    hrp::rx::FoldedPreambleAcquirer acq;
    auto xcorr_config = cfg_.acquisition.xcorr_config;
    xcorr_config.native_rate_hz = fs;
    acq.configure(xcorr_config);
    ScanGate autocorr_gate;
    autocorr_gate.enabled = cfg_.acquisition.scan_suspend_when_locked;
    const int64_t autocorr_lookback =
        (cfg_.acquisition.resume_lookback == -1)
            ? acq.required_window_samples() + int64_t(window)
            : int64_t(cfg_.acquisition.resume_lookback);

    // ---- lock ------------------------------------------------------------
    hrp::rx::PeriodicLockTracker lock(cfg_.lock_config);
    LockFeedbackQueue feedback_queue(cfg_.lock_config.feedback_queue_capacity);
    hrp::rx::LockState last_state = lock.state();

    const bool tracing = !cfg_.rx_trace_path.empty();
    RxTrace trace(tracing ? cfg_.rx_trace_capacity : 0);
    PacketWorkerPool workers(cfg_, sink, cfg_.sync_template, feedback_queue);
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

    const bool async = cfg_.async_acquire_snapshot && !cfg_.sync_lock_on_unpaced_replay;
    if (async && (!is_1250 || cfg_.timed_mode || cfg_.acquire_window_samples > window || !std::isfinite(cfg_.acquire_snapshot_ms) ||
                  cfg_.acquire_snapshot_ms <= 0 || cfg_.acquire_snapshot_ms > 50))
        throw std::invalid_argument("invalid X420 snapshot mode or length");
    const size_t target = async ? std::llround(fs * cfg_.acquire_snapshot_ms / 1000) : 0;
    if (async && target < 2*fs*cfg_.lock_config.nominal_period_s + cfg_.acquire_window_samples)
        throw std::invalid_argument("snapshot must cover two periods and a frame");
    size_t capacity = 0;
    if (async) {
        capacity = 1;
        while (capacity < target) capacity *= 2;
    }
    hrp::rx::FoldedPreambleAcquirer scanner;
    if (async) scanner.configure(xcorr_config);
    size_t filled = 0;
    int64_t origin = 0;
    PacketRequest prototype;
    std::atomic<size_t> admitted{0}, rejected{0};
    hrp::rx::PreambleXcorrStats snapshot_stats;
    bool snapshot_pending = false;
    uint64_t snapshot_id = uint64_t(1) << 63;
    AcqSnapshotWorker snapshot(capacity, [&] {
        auto& iq = snapshot.samples;
        for (size_t i=0; i<target; i+=block)
            remove_rx_dc(iq.data()+i, std::min(block,target-i));
        scanner.reset(0);
        while (scanner.probe()+scanner.required_window_samples() <= int64_t(target)) {
            double metric = 0;
            auto seed = scanner.scan(iq.data(), iq.size(), 0, &metric);
            if (seed < int64_t(prototype.guard)) continue;
            const size_t offset = seed - prototype.guard;
            if (offset + cfg_.acquire_window_samples > target) continue;
            auto req = prototype;
            req.id = snapshot_id++;
            req.seed = origin + seed;
            req.window_start = origin + offset;
            if (workers.submit_snapshot(req, iq.data()+offset, cfg_.acquire_window_samples))
                ++admitted;
            else
                ++rejected;
        }
        snapshot_stats.windows_scanned += scanner.stats().windows_scanned;
        snapshot_stats.stage2_promoted += scanner.stats().stage2_promoted;
        snapshot_stats.seeds_emitted += scanner.stats().seeds_emitted;
    });
    const auto collect = [&] {
        snapshot_pending = false;
        stats_.acq_seeds = snapshot_stats.seeds_emitted;
        const auto count = admitted.exchange(0);
        const auto drops = rejected.exchange(0);
        stats_.windows_submitted += count;
        stats_.admitted += count;
        stats_.cand_admitted += count;
        stats_.cand_dropped_queue += drops;
        stats_.dropped_queue += drops;
        stats_.cand_submit_attempts += count + drops;
        stats_.submit_attempts += count + drops;
    };

    // ---- open & start ----------------------------------------------------
    emit_tone_messages();
    workers.start();
    try {
        if (!src->open())
            throw std::runtime_error(
                "cannot open UHD/replay or tone configuration");
        if (std::abs(src->actual_rx_rate() - fs) > .5)
            throw std::runtime_error("unexpected RX rate");
        if (live)
            sink.info("TIMED_LIVE_UHD_ENABLED spc=" + std::to_string(cfg_.timed_plan.alignment) +
                      " lead_us=" + std::to_string(cfg_.timed_plan.command_lead_s*1e6) +
                      " lookahead=" + std::to_string(cfg_.timed_plan.max_lookahead));
        if (!src->start_stream())
            throw std::runtime_error("cannot start RX stream");
    } catch (...) {
        workers.stop();
        src->close();
        throw;
    }
    {
        std::ostringstream message;
        message << "STREAM_STARTED native_rate=" << std::llround(src->actual_rx_rate())
                << " tone_hz=" << std::llround(cfg_.tone_frequency_hz)
                << " period_ms=" << cfg_.tone_period_s * 1000
                << " training_ms=" << cfg_.tone_training_s * 1000;
        sink.info(message.str());
    }

    if (is_1250)
        sink.info("RX_DC_REMOVE mode=block_median");
    const auto started = steady_clock::now();
    workers.set_trace_epoch(started);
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
                    tp.predicted_rel_work = cfg_.predict_work_sample(plan.predicted_origin - plan.window_start);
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
                    tp.predicted_rel_work = cfg_.predict_work_sample(tp.seed - tp.window_start);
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

    const auto schedule_live = [&] {
        auto& pending = submissions.timed_pending();
        if (live->timed_locked() && (!lock.scheduled() || live->needs_reacquire())) {
            for (auto& request : pending) lock.abandon_slot(request.slot_index);
            pending.clear();
            live->enter_acquire();
            lock.note_time_discontinuity();
            submissions.reset_cursor();
            acq.reset(end);
            valid_begin = end;
            sync_pre_guard();
            sink.info("TIMED_REACQUIRE");
            return;
        }
        if (!live->timed_locked() && lock.locked()) {
            live->enter_timed_locked();
            submissions.flush_pending_on_gap();
            timed_cursor = end;
        }
        if (!live->timed_locked() || pending.size() >= cfg_.timed_plan.max_lookahead) return;
        timed_cursor = std::max(timed_cursor,live->earliest_abs());
        for (size_t attempt=0; pending.size()<cfg_.timed_plan.max_lookahead &&
                               attempt<cfg_.timed_plan.max_lookahead+4; ++attempt) {
            hrp::rx::TargetSlotPlan plan;
            if (!lock.next_plan(timed_cursor,plan)) break;
            timed_cursor = plan.window_end;
            const auto count = size_t(plan.window_end-plan.window_start);
            if (!live->queue_window(plan.window_start,count,plan.generation)) {
                lock.abandon_slot(plan.slot_index);
                ++stats_.target_expired;
                continue;
            }
            WindowSubmissionTracker::TimedPending tp;
            tp.id = submissions.next_report_id();
            tp.seed = plan.predicted_origin;
            tp.window_start = plan.window_start;
            tp.predicted_rel_work = cfg_.predict_work_sample(tp.seed-tp.window_start);
            tp.guard = plan.pre_guard;
            tp.slot_index = plan.slot_index;
            tp.generation = plan.generation;
            tp.remove_window_dc = true;
            tp.target_slot = tp.feeds_lock = true;
            tp.count = count;
            pending.push_back(tp);
            lock.commit_live_timed_plan(plan);
            ++stats_.target_slots;
        }
    };

    RxTraceRecord rec;
    const auto ns = [&] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            steady_clock::now() - started).count();
    };
    bool lease_stall = false;
    const auto protect_ring = [&](int64_t required_floor) {
        const auto earliest = workers.min_active_ring_start();
        if (tracing && earliest != INT64_MAX)
            rec.ring_margin = std::min(rec.ring_margin, earliest - required_floor);
        if (earliest >= required_floor)
            return true;
        ++stats_.ring_headroom_waits;
        const auto begin_wait = tracing ? ns() : 0;
        const bool ready = cfg_.ring_protect_timeout_us
            ? workers.wait_ring_headroom(required_floor,
                  std::chrono::microseconds(cfg_.ring_protect_timeout_us))
            : workers.wait_ring_headroom(required_floor);
        if (tracing) {
            const auto elapsed = ns() - begin_wait;
            rec.t_protect_ns += elapsed;
            if (rec.t_recv_exit_ns) rec.post_wait_ns += elapsed;
        }
        if (ready)
            return true;
        if (cfg_.ring_protect_timeout_us && workers.failure().empty()) {
            lease_stall = true;
            ++stats_.ring_lease_stalls;
            return false;
        }
        error_ = workers.failure();
        sink.info("WORKER_ERROR " + error_);
        failed_ = failed = true;
        return false;
    };
    const auto floor_for_write = [&](int64_t start, size_t count) {
        return start + static_cast<int64_t>(count) -
               static_cast<int64_t>(ring.ring_size() - ring.mirror_size());
    };

    while (!interrupted(cfg_, stop_requested_) &&
           (cfg_.duration_s <= 0.0 ||
            std::chrono::duration<double>(steady_clock::now() - started).count() <
                cfg_.duration_s) &&
           (cfg_.max_windows == 0 || stats_.windows_submitted < cfg_.max_windows)) {
        if (tracing) {
            rec = {};
            rec.ring_margin = INT64_MAX;
            rec.t_recv_enter_ns = ns();
        }
        lease_stall = false;
        radio::StreamReadMeta meta;
        auto* direct = ring.direct_write_view(end, block);
        auto* dst = direct ? direct : incoming.data();
        const auto read_samples = [&]() -> size_t {
            if (!protect_ring(floor_for_write(end, block))) {
                if (!lease_stall) return 0;
                direct = nullptr;
                dst = incoming.data();
            }
            if (tracing) rec.t_recv_enter_ns = ns();
            return src->read_samples(dst, block, meta);
        };

        bool tone_skipped = false;
        size_t n = 0;
        const auto idle = cfg_.locked_idle_discard && !cfg_.timed_mode && autocorr_gate.suspended
            ? submissions.idle_discard_budget(end, block) : 0;
        const bool capturing = async && !lock.scheduled();
        const bool scanning = async && snapshot.busy();
        if (snapshot_pending && !scanning) collect();
        if (!capturing) filled = 0;
        if (capturing) {
            direct = nullptr;
            n = scanning ? src->read_samples(discard_buf, block, meta)
                         : src->read_samples(snapshot.samples.data()+filled,
                               std::min(block, target-filled), meta);
            tone_skipped = n > 0;
            if (scanning) stats_.idle_discarded_samples += n;
        } else if (idle > 0) {
            direct = nullptr;
            n = src->read_samples(discard_buf, std::min<size_t>(idle, block), meta);
            tone_skipped = n > 0;
            stats_.idle_discarded_samples += n;
        } else if (tone_window && decorator && !cfg_.timed_mode &&
            lock.state() == hrp::rx::LockState::Locked &&
            autocorr_gate.suspended && !submissions.has_pending_acquire()) {
            const int64_t budget =
                submissions.tone_skip_budget(end, block);
            if (budget > 0) {
                n = decorator->skip_samples(
                    std::min<size_t>(block, static_cast<size_t>(budget)), meta);
                tone_skipped = (n > 0);
                if (n == 0 && meta.is_gap) {
                    n = read_samples();
                    tone_skipped = false;
                }
            } else {
                n = read_samples();
            }
        } else {
            n = read_samples();
        }
        if (failed)
            break;

        if (tracing) rec.t_recv_exit_ns = rec.t_copy_done_ns = ns();
        if (is_1250)
            stream_samples += n;
        stats_.rx_seq_errors += meta.out_of_sequence;
        stats_.rx_timeouts += meta.timeout;
        if (meta.error_code && !meta.overflow && !meta.timeout && !meta.out_of_sequence)
            ++stats_.rx_other_errors;
        if (!cfg_.timed_mode && meta.gap_samples > 0)
            stats_.rx_lost_samples += meta.gap_samples;
        if (meta.overflow)
            ++stats_.rx_overflows;
        if (meta.is_gap || (n && meta.start_sample_abs != end)) {
            filled = 0;
            const bool planned = cfg_.timed_mode && (!live || n);
            if (live && !n && live->timed_locked() && !submissions.timed_pending().empty()) {
                auto& pending = submissions.timed_pending();
                lock.note_slot_outcome(pending.front().slot_index, hrp::rx::TargetSlotOutcome::NotDetected);
                pending.pop_front();
            }
            if (!planned)
                ++stats_.gaps;
            // RX_PLANNED_GAP is expected in timed mode; suppress it for now.
            // sink.info(std::string(planned ? "RX_PLANNED_GAP" : "RX_GAP") +
            //           " sample=" + std::to_string(meta.start_sample_abs) +
            //           " error_code=" + std::to_string(meta.error_code) +
            //           " gap_samples=" + std::to_string(meta.gap_samples));
            if (!planned)
                sink.info("RX_GAP" +
                          std::string(" sample=") + std::to_string(meta.start_sample_abs) +
                          " error_code=" + std::to_string(meta.error_code) +
                          " gap_samples=" + std::to_string(meta.gap_samples));
            submissions.flush_pending_on_gap();
            if (meta.start_sample_abs < end ||
                meta.start_sample_abs > INT64_MAX - static_cast<int64_t>(history_size + block)) {
                failed_ = failed = true;
                error_ = "invalid RX gap position";
                break;
            }
            end = meta.start_sample_abs;
            valid_begin = end;
            acq.reset(end);
            // Forward jumps only threaten readers below the new write floor.
            if (!lease_stall && !protect_ring(floor_for_write(end, std::max(n, block))) &&
                !lease_stall)
                break;
            if (!lease_stall && n && direct && !tone_skipped) {
                direct = ring.direct_write_view(end, n);
                if (direct) {
                    if (dst != direct)
                        std::memmove(direct, dst, n * sizeof(*dst));
                    dst = direct;
                } else {
                    std::copy_n(dst, n, incoming.data());
                    dst = incoming.data();
                }
            }
            if (!cfg_.timed_mode || (live && !live->timed_locked() && !n))
                lock.note_time_discontinuity();
            submissions.reset_cursor();
        }

        else if (capturing && !scanning && n) {
            if (!filled) origin = end;
            filled += n;
            if (filled == target) {
                prototype.guard = cur_pre_guard;
                prototype.predicted_rel_work = cfg_.predict_work_sample(cur_pre_guard);
                prototype.generation = lock.generation();
                prototype.feeds_lock = true;
                snapshot_pending = true;
                snapshot.publish();
                filled = 0;
            }
        }
        if (lease_stall && n) {
            sink.info("RX_GAP reason=lease sample=" + std::to_string(end) +
                      " gap_samples=" + std::to_string(n));
            ++stats_.gaps;
            submissions.flush_pending_on_gap();
            end += n;
            valid_begin = end;
            acq.reset(end);
            lock.note_time_discontinuity();
            submissions.reset_cursor();
            meta.is_gap = true;
            meta.gap_samples += n;
            n = 0;
        }
        if (n) {
            const auto frontend_start = steady_clock::now();
            if (!tone_skipped) {
                if (is_1250 && !(cfg_.worker_side_dc_removal && async) && !(live && live->timed_locked()))
                    remove_rx_dc(dst, n);
                if (direct) {
                    ring.publish_direct_write(end, n);
                } else {
                    ring.write_block(end, dst, n);
                }
            }
            end += n;
            valid_begin = tone_skipped
                              ? end
                              : std::max(valid_begin,
                                         end - int64_t(history_size));
            if (tracing) rec.t_copy_done_ns = ns();
            const auto copy_done = steady_clock::now();
            if (!cfg_.timed_mode || (live && !live->timed_locked())) {
                const auto gate_action = autocorr_gate.update(
                    lock.scheduled(), end, valid_begin, autocorr_lookback, n);
                if (gate_action.reset) {
                    acq.reset(gate_action.reset_at);
                }
                if (!async && gate_action.scan) {
                    while (acq.probe() + acq.required_window_samples() <= end) {
                        double metric = 0.0;
                        const auto seed =
                            acq.scan(ring.data(), ring.ring_size(), valid_begin,
                                     &metric);
                        if (seed < 0)
                            continue;
                        submissions.handle_autocorr_seed(
                            seed, metric, valid_begin, cur_pre_guard);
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

        if (!cfg_.timed_mode || (live && !live->timed_locked())) {
            if (cfg_.sync_lock_on_unpaced_replay) {
                feedback_queue.drain(lock);
                submissions.sync_cursor_after_drain();
            }
            sync_pre_guard();
            submissions.submit_continuous_target_windows(end, valid_begin, ring);
            if (cfg_.sync_lock_on_unpaced_replay && workers.backlog())
                wait_drain_for_lock_step();
        }

        if (timed || (live && live->timed_locked())) {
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
        if (live && !meta.is_eof) schedule_live();
        if (tracing) {
            rec.t_scan_done_ns = ns();
            rec.samples = n;
            rec.start_sample_abs = meta.start_sample_abs;
            rec.gap_samples = meta.gap_samples;
            rec.error_code = meta.error_code;
            rec.flags = (cfg_.timed_mode << 5) | ((idle > 0 || (capturing && scanning)) << 4) | meta.overflow | (meta.out_of_sequence << 1) | (meta.has_time_spec << 2) | (meta.is_gap << 3);
            rec.lock_state = static_cast<uint8_t>(lock.state());
            rec.backlog = workers.backlog();
            trace.push(rec);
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

    snapshot.stop();
    if (snapshot_pending) collect();
    snapshot.busy(); // propagate a final scan failure
    src->close();
    sink.snapshot(source_stats(), stats_.gaps, workers.backlog());

    // EOF partial-window flush (bistatic radar replay).
    if (cfg_.eof_flush_partial && !failed &&
        !interrupted(cfg_, stop_requested_) &&
        (cfg_.max_windows == 0 || stats_.windows_submitted < cfg_.max_windows))
        submissions.eof_flush_partial(end, valid_begin, ring);

    if (live) {
        auto& pending = submissions.timed_pending();
        while (!pending.empty() && pending.back().window_start >= end) {
            lock.abandon_slot(pending.back().slot_index);
            pending.pop_back();
        }
    }
    submissions.flush_pending_at_eof();
    workers.stop();
    workers.dump_leases();
    trace.dump(cfg_.rx_trace_path);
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
    if (stats_.idle_discarded_samples) costs << " idle_discarded_samples=" << stats_.idle_discarded_samples;
    if (stats_.ring_lease_stalls) costs << " ring_lease_stalls=" << stats_.ring_lease_stalls;
    if (stats_.ring_headroom_waits)
        costs << " ring_headroom_waits=" << stats_.ring_headroom_waits;
    if (tone_window) {
        costs << " tone_skipped_samples=" << st.skipped_samples
              << " tone_skip_us=" << st.skip_us;
    }
    {
        const auto& xs = async ? snapshot_stats : acq.stats();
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
          << workers.interference_events()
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
    stats_.interference_events = workers.interference_events();
    stats_.target_dedup = workers.target_dedup();
    stats_.windows_completed =
        workers.completed();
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
    if (live) sink.info("TIMED_LIVE late_commands=" +
                        std::to_string(live->late_commands()) +
                        " discarded_tail_samples=" + std::to_string(live->discarded_tail_samples()) +
                        " invalid_chunks=" + std::to_string(live->invalid_chunks()) +
                        " early_eobs=" + std::to_string(live->early_eobs()));
    if (is_1250 || stats_.rx_overflows || stats_.rx_seq_errors || stats_.rx_lost_samples ||
        stats_.rx_timeouts || stats_.rx_other_errors)
        sink.info("RX_TRANSPORT rx_overflow=" + std::to_string(stats_.rx_overflows) +
                  " seq_error=" + std::to_string(stats_.rx_seq_errors) +
                  " lost_samples=" + std::to_string(stats_.rx_lost_samples) +
                  " timeouts=" + std::to_string(stats_.rx_timeouts) +
                  " other_errors=" + std::to_string(stats_.rx_other_errors));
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
