/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/tx/tx_engine.h>

#include <openuwb/radio/file_tx_burst_sink.h>
#include <openuwb/radio/fake_tx_burst_sink.h>
#ifdef UWB_HAVE_UHD
#include <openuwb/radio/uhd_tx_burst_sink.h>
#endif
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/support/condition_variable.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace openuwb {
namespace runtime { namespace tx {
namespace {

using SteadyClock = std::chrono::steady_clock;

void accumulate_profile(hrp::tx::SparseSynthProfile& dst,
                        const hrp::tx::SparseSynthProfile& src)
{
    dst.setup_us += src.setup_us;
    dst.kernel_us += src.kernel_us;
    dst.accumulate_us += src.accumulate_us;
    dst.quantize_us += src.quantize_us;
    dst.scan_peak_us += src.scan_peak_us;
    dst.prefix_copy_us += src.prefix_copy_us;
    dst.prefix_refresh_us += src.prefix_refresh_us;
    dst.event_gen_us += src.event_gen_us;
}

struct TxSlot {
    enum class State { Free, Filling, Ready };

    State state = State::Free;
    uint64_t seq = 0;
    bool skip = false;
    std::string error;
    TxFrameScheduleSpec spec;
    std::string sfd_storage; // stable storage for spec.mod_cfg.sfd_mode
    /// Prefix snapshot (shared, immutable) + dynamic PHR/payload tail.  The
    /// sender slices both into burst fragments without copying the prefix.
    openuwb::hrp::tx::SplitWaveform split_wave;
    double synth_us = 0.0;
    double build_us = 0.0;
    double event_gen_us = 0.0;
    hrp::tx::SparseSynthProfile profile;
    size_t events = 0;
    size_t prefix_samples = 0;
    bool used_sparse = false;
    bool fallback_legacy = false;
    bool prefix_hit = false;
};

int64_t safe_switch_period_ticks(double seconds, double rate_hz)
{
    if (!(seconds > 0.0) || !(rate_hz > 0.0) || !std::isfinite(seconds))
        return 0;
    const double ticks = seconds * rate_hz;
    if (ticks >= static_cast<double>(std::numeric_limits<int64_t>::max()))
        return std::numeric_limits<int64_t>::max();
    return static_cast<int64_t>(ticks);
}

bool load_taps_if_needed(openuwb::hrp::tx::SynthConfig& wf,
                         const std::string& resource_dir,
                         std::string& error)
{
    if (!wf.resampler_taps.empty())
        return true;
    const std::string path = runtime::resolve_tx_resampler_taps(
        wf.native_rate_hz, resource_dir);
    if (path.empty()) {
        error = "cannot locate TX resampler taps file (tx_48_65.f32 / tx_32_65.f32)";
        return false;
    }
    std::string lerr;
    if (!runtime::load_binary_vector(path, wf.resampler_taps, lerr)) {
        error = lerr;
        return false;
    }
    return true;
}

bool load_waveform_file(const std::string& path,
                        std::vector<std::complex<int16_t>>& out,
                        std::string& error)
{
    if (path.size() >= 5 && path.compare(path.size() - 5, 5, ".cf32") == 0) {
        std::vector<std::complex<float>> cf;
        if (!runtime::load_binary_vector(path, cf, error))
            return false;
        out.resize(cf.size());
        dsp::Sc16QuantizeStats stats{};
        return dsp::quantize_cf32_to_sc16(cf.data(), cf.size(), 0.0f,
                                          out.data(), &stats);
    }
    return runtime::load_binary_vector(path, out, error);
}

/// Finalizes an owned FileTxBurstSink exactly once on every run() exit path.
struct FileSinkFinalizer {
    radio::FileTxBurstSink* sink = nullptr;

    FileSinkFinalizer() = default;
    explicit FileSinkFinalizer(radio::FileTxBurstSink* s) : sink(s) {}
    ~FileSinkFinalizer()
    {
        if (sink != nullptr)
            sink->finalize();
    }
    FileSinkFinalizer(const FileSinkFinalizer&) = delete;
    FileSinkFinalizer& operator=(const FileSinkFinalizer&) = delete;
};

} // namespace

TxEngine::TxEngine(const TxEngineConfig& cfg, openuwb::radio::ITxBurstSink& backend)
    : cfg_(cfg), backend_(&backend)
{
}

TxEngine::TxEngine(const TxEngineConfig& cfg)
    : cfg_(cfg)
{
}

void TxEngine::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
    if (cfg_.frame_source)
        cfg_.frame_source->request_stop();
    if (backend_ != nullptr)
        backend_->request_stop();
}

bool TxEngine::run(TxEngineStats& stats_out, std::string& error)
{
    stats_out = TxEngineStats{};
    error.clear();

    // Construct the backend from the flattened config unless one was injected.
    std::unique_ptr<radio::ITxBurstSink> backend_owner;
    radio::FileTxBurstSink* file_sink = nullptr;
    if (backend_ == nullptr) {
        switch (cfg_.backend_kind) {
        case TxBackendKind::FileSink: {
            if (cfg_.sink_file.empty()) {
                error = "TxBackendKind::FileSink requires a non-empty sink_file";
                return false;
            }
            radio::FileTxBurstSink::Config fcfg;
            fcfg.output_sc16_path = cfg_.sink_file;
            fcfg.rate_hz = cfg_.burst.rate_hz;
            fcfg.center_freq_hz = cfg_.burst.channels.empty()
                ? 6489.6e6
                : cfg_.burst.channels[0].center_freq_hz;
            auto sink = std::make_unique<radio::FileTxBurstSink>(fcfg);
            file_sink = sink.get();
            backend_owner = std::move(sink);
            break;
        }
        case TxBackendKind::Fake: {
            radio::FakeTxBurstSink::Config fcfg;
            fcfg.device_time_start = 0;
            fcfg.device_time_auto_advance = (cfg_.fake_auto_advance_ticks > 0)
                ? cfg_.fake_auto_advance_ticks
                : cfg_.scheduler.pri_num;
            fcfg.channel_count = cfg_.burst.channels.size();
            backend_owner = std::make_unique<radio::FakeTxBurstSink>(fcfg);
            break;
        }
        case TxBackendKind::Uhd:
        default:
#ifdef UWB_HAVE_UHD
            backend_owner = std::make_unique<radio::UhdTxBurstSink>(cfg_.burst);
            break;
#else
            error = "UHD support is disabled in this build (TxBackendKind::Uhd)";
            return false;
#endif
        }
    }
    radio::ITxBurstSink* backend = backend_ ? backend_ : backend_owner.get();
    FileSinkFinalizer file_finalizer(file_sink);

    const bool realtime =
        cfg_.frame_source && !cfg_.frame_source->is_static();
    if (!realtime) {
        // ---- legacy single-buffer path (zero-copy, no worker threads) ----
        openuwb::hrp::tx::SynthConfig wf = cfg_.waveform;
        if (!load_taps_if_needed(wf, cfg_.resource_dir, error))
            return false;
        wf.enable_sparse_synth = cfg_.enable_sparse_synth;
        if (cfg_.frame_source)
            wf.max_native_samples_hint = std::max(
                wf.max_native_samples_hint,
                cfg_.frame_source->max_native_samples_hint());
        openuwb::hrp::tx::WaveformSynthesizer builder(wf);
        if (!builder.prepare(error))
            return false;

        std::vector<std::complex<int16_t>> sc16_wave;
        if (!cfg_.waveform_file.empty()) {
            if (!load_waveform_file(cfg_.waveform_file, sc16_wave, error))
                return false;
            stats_out.frames_generated = 1;
        } else if (cfg_.frame_source) {
            if (!cfg_.frame_source->prepare(error))
                return false;
            TxFrameScheduleSpec spec;
            spec.synth.psdu.reserve(127);
            std::string ferr;
            const auto st = cfg_.frame_source->next_frame(0, spec, ferr);
            if (st != TxFrameStatus::Ready) {
                error = ferr.empty() ? "static frame source produced no frame"
                                     : ferr;
                return false;
            }
            openuwb::hrp::tx::SynthDiagnostics bstats;
            if (!builder.synthesize(spec.synth, sc16_wave, &bstats, nullptr, &error))
                return false;
            stats_out.frames_generated = 1;
            stats_out.frames_fallback_legacy += bstats.fallback_legacy ? 1 : 0;
            stats_out.prefix_snapshot_hits += bstats.synth.prefix_hit ? 1 : 0;
            stats_out.build_us_total += bstats.build_us;
            stats_out.event_gen_us_total += bstats.event_gen_us;
            accumulate_profile(stats_out.profile_total, bstats.synth.profile);
        } else {
            if (!builder.synthesize_default(sc16_wave, nullptr, &error))
                return false;
        }

        if (sc16_wave.empty()) {
            error = "built TX waveform is empty";
            return false;
        }
        stats_out.burst_samples = sc16_wave.size();

        support::BurstSchedulePrepared sched_prep;
        if (!support::prepare_burst_schedule(cfg_.scheduler, sched_prep, &error))
            return false;
        if (!backend->prepare(error))
            return false;

        const int64_t arm_ticks =
            std::max<int64_t>(sched_prep.pre_guard_ticks + 1,
                              std::llround(cfg_.arm_delay_s * cfg_.burst.rate_hz));
        const int64_t now0 = backend->device_time_ticks();

        support::BurstScheduleGrid grid(sched_prep);
        if (!grid.arm(now0 + arm_ticks, 0)) {
            error = "failed to arm TX BurstScheduleGrid";
            return false;
        }

        const size_t n_ch = cfg_.burst.channels.size();
        if (n_ch == 0 || n_ch > radio::kEchoMaxTxChannels) {
            error = "burst channels count must be in 1..kEchoMaxTxChannels";
            return false;
        }
        const uint64_t max_frag =
            std::max<uint64_t>(1, cfg_.burst.max_fragment_size);

        std::vector<uint8_t> dyn_psdu = cfg_.waveform.psdu;
        if (cfg_.dynamic_seq && dyn_psdu.size() < 4)
            dyn_psdu.resize(4, 0);

        std::array<radio::BurstFragment, support::kBurstMaxFragmentsPerBurst> frags{};
        std::array<radio::TxBurstFragment, support::kBurstMaxFragmentsPerBurst>
            multi_frags{};

        const auto t_start = SteadyClock::now();
        uint64_t seq = 0;

        while (!stop_requested() &&
               !backend->stop_requested()) {
            if (cfg_.max_pulses > 0 && seq >= cfg_.max_pulses)
                break;
            if (cfg_.duration_s > 0.0) {
                const double dt = std::chrono::duration<double>(
                    SteadyClock::now() - t_start).count();
                if (dt >= cfg_.duration_s)
                    break;
            }

            if (cfg_.dynamic_seq && !cfg_.frame_source &&
                cfg_.waveform_file.empty()) {
                dyn_psdu[0] = static_cast<uint8_t>(seq & 0xFF);
                dyn_psdu[1] = static_cast<uint8_t>((seq >> 8) & 0xFF);
                dyn_psdu[2] = static_cast<uint8_t>((seq >> 16) & 0xFF);
                dyn_psdu[3] = static_cast<uint8_t>((seq >> 24) & 0xFF);
                openuwb::hrp::tx::FrameSynthSpec dyn_spec;
                dyn_spec.mod_cfg = cfg_.waveform.mod_cfg;
                dyn_spec.psdu = dyn_psdu;
                dyn_spec.append_fcs = cfg_.waveform.append_fcs;
                dyn_spec.gain_mode = openuwb::hrp::tx::GainMode::AutoPeak;
                dyn_spec.amplitude_scale = 1.0f;
                dyn_spec.sc16_scale = cfg_.waveform.sc16_scale;
                if (!builder.synthesize(dyn_spec, sc16_wave, nullptr, nullptr,
                                        &error)) {
                    return false;
                }
            }

            support::ScheduledBurstSlot slot;
            int64_t tx_ticks = 0;
            if (cfg_.burst.timed_mode) {
                const int64_t now = backend->device_time_ticks();
                const auto st = grid.next_schedule(now, slot);
                if (st == support::BurstScheduleStatus::SkipLimitExceeded ||
                    st == support::BurstScheduleStatus::GridOverflow ||
                    st == support::BurstScheduleStatus::NotArmed) {
                    error = "BurstScheduleGrid schedule failure";
                    return false;
                }
                stats_out.skipped_slots += slot.skipped;
                tx_ticks = slot.t_tx_whole;
            } else {
                slot.index = seq;
                tx_ticks = 0;
            }

            const uint64_t total_samps = sc16_wave.size();
            const size_t n_frags = static_cast<size_t>(
                (total_samps + max_frag - 1) / max_frag);
            if (n_frags == 0 || n_frags > support::kBurstMaxFragmentsPerBurst) {
                error = "burst fragment count exceeds support::kBurstMaxFragmentsPerBurst";
                return false;
            }

            const int16_t* raw_ptr =
                reinterpret_cast<const int16_t*>(sc16_wave.data());
            for (size_t i = 0; i < n_frags; ++i) {
                const uint64_t off = static_cast<uint64_t>(i) * max_frag;
                const uint64_t cnt =
                    std::min<uint64_t>(max_frag, total_samps - off);
                unsigned flags = 0;
                if (i == 0) {
                    flags |= radio::kFlagStartOfBurst;
                    if (cfg_.burst.timed_mode)
                        flags |= radio::kFlagTimeSpec;
                }
                if (i + 1 == n_frags)
                    flags |= radio::kFlagEndOfBurst;

                if (n_ch == 1) {
                    frags[i].tx_data = raw_ptr + 2 * off;
                    frags[i].rx_data = nullptr;
                    frags[i].offset = off;
                    frags[i].count = cnt;
                    frags[i].flags = flags;
                    frags[i].device_ticks =
                        (i == 0 && cfg_.burst.timed_mode) ? tx_ticks : 0;
                } else {
                    multi_frags[i].offset = off;
                    multi_frags[i].count = cnt;
                    multi_frags[i].flags = flags;
                    multi_frags[i].device_ticks =
                        (i == 0 && cfg_.burst.timed_mode) ? tx_ticks : 0;
                    for (size_t c = 0; c < n_ch; ++c)
                        multi_frags[i].tx_data[c] = raw_ptr + 2 * off;
                }
            }

            openuwb::radio::TxSendRequest req;
            req.schedule_index = slot.index;
            req.timed = cfg_.burst.timed_mode;
            req.tx_ticks = tx_ticks;
            req.total_samples = total_samps;
            req.channel_count = n_ch;
            req.fragments = (n_ch == 1) ? frags.data() : nullptr;
            req.multi_fragments = (n_ch > 1) ? multi_frags.data() : nullptr;
            req.fragment_count = n_frags;

            openuwb::radio::TxSendResult res;
            ++stats_out.pulses_attempted;
            const auto bst = backend->send_burst(req, res);
            if (bst == radio::BurstStatus::Ok ||
                bst == radio::BurstStatus::PartialHandled) {
                ++stats_out.pulses_sent;
                stats_out.total_samples_sent += res.samples_sent;
            } else if (bst == radio::BurstStatus::StopDuringIo) {
                break;
            } else {
                ++stats_out.pulses_failed;
                if (bst == radio::BurstStatus::LateCommand)
                    ++stats_out.late_commands;
            }
            ++seq;
        }

        stats_out.elapsed_s = std::chrono::duration<double>(
            SteadyClock::now() - t_start).count();
        stats_out.tx_async = backend->tx_async_counts();
        return true;
    }

    // ---- real-time path: producer -> workers -> ordered send ----
    const size_t slot_depth = (cfg_.slot_depth == 0) ? 6 : cfg_.slot_depth;
    if (slot_depth < 2 || slot_depth > 32) {
        error = "slot_depth must be in 2..32";
        return false;
    }
    if (cfg_.burst.channels.empty() ||
        cfg_.burst.channels.size() > radio::kEchoMaxTxChannels) {
        error = "burst channels count must be in 1..kEchoMaxTxChannels";
        return false;
    }
    if (cfg_.synth_workers < 1 || cfg_.synth_workers > 8) {
        error = "synth_workers must be in 1..8";
        return false;
    }
    if (!cfg_.frame_source->prepare(error))
        return false;

    openuwb::hrp::tx::SynthConfig wf = cfg_.waveform;
    if (!load_taps_if_needed(wf, cfg_.resource_dir, error))
        return false;
    wf.enable_sparse_synth = cfg_.enable_sparse_synth;
    wf.max_native_samples_hint = std::max(
        wf.max_native_samples_hint,
        cfg_.frame_source->max_native_samples_hint());

    std::vector<std::unique_ptr<openuwb::hrp::tx::WaveformSynthesizer>> builders;
    builders.reserve(cfg_.synth_workers);
    for (size_t i = 0; i < cfg_.synth_workers; ++i) {
        auto b = std::make_unique<openuwb::hrp::tx::WaveformSynthesizer>(wf);
        if (!b->prepare(error))
            return false;
        builders.push_back(std::move(b));
    }

    support::BurstSchedulePrepared sched_prep;
    if (!support::prepare_burst_schedule(cfg_.scheduler, sched_prep, &error))
        return false;
    if (!backend->prepare(error))
        return false;

    const double rate_hz = cfg_.burst.rate_hz;
    const int64_t lead_ticks = std::max<int64_t>(1, cfg_.lead_ticks);
    const int64_t global_pri = std::max<int64_t>(
        1, sched_prep.pri_num / std::max<int64_t>(1, sched_prep.pri_den));
    const int64_t arm_ticks =
        std::max<int64_t>(sched_prep.pre_guard_ticks + 1,
                          std::llround(cfg_.arm_delay_s * rate_hz));

    const size_t n_ch = cfg_.burst.channels.size();
    const uint64_t max_frag =
        std::max<uint64_t>(1, cfg_.burst.max_fragment_size);
    const size_t max_native =
        std::max<size_t>(1, wf.max_native_samples_hint);

    const size_t depth = slot_depth;
    std::vector<TxSlot> slots(depth);
    for (auto& s : slots) {
        s.spec.synth.psdu.reserve(127);
        s.sfd_storage = "ieee";
        s.spec.synth.mod_cfg.sfd_mode = s.sfd_storage.c_str();
        s.split_wave.tail_sc16.reserve(max_native);
    }

    std::mutex m;
    support::ConditionVariable cv_space;
    support::ConditionVariable cv_work;
    support::ConditionVariable cv_ready;
    std::deque<size_t> work;
    bool producer_done = false;
    uint64_t produced_end = 0; // first seq NOT produced
    std::atomic<bool> abort{ false };

    const auto t_start = SteadyClock::now();

    auto elapsed_s = [&]() {
        return std::chrono::duration<double>(SteadyClock::now() - t_start)
            .count();
    };

    // ---- producer ----
    std::thread producer([&]() {
        TxFrameScheduleSpec local;
        local.synth.psdu.reserve(127);
        local.synth.mod_cfg.sfd_mode = "ieee";
        uint64_t seq = 0;
        while (!stop_requested() &&
               !backend->stop_requested() && !abort.load()) {
            if (cfg_.max_pulses > 0 && seq >= cfg_.max_pulses)
                break;
            if (cfg_.duration_s > 0.0 && elapsed_s() >= cfg_.duration_s)
                break;

            const size_t idx = static_cast<size_t>(seq % depth);
            {
                std::unique_lock<std::mutex> lk(m);
                while (slots[idx].state != TxSlot::State::Free) {
                    if (stop_requested() || backend->stop_requested() ||
                        abort.load())
                        break;
                    cv_space.wait_for(lk, std::chrono::milliseconds(10));
                }
                if (stop_requested() || backend->stop_requested() ||
                    abort.load())
                    break;
                slots[idx].state = TxSlot::State::Filling;
                slots[idx].seq = seq;
                slots[idx].skip = false;
                slots[idx].error.clear();
                slots[idx].used_sparse = false;
                slots[idx].fallback_legacy = false;
                slots[idx].prefix_hit = false;
            }

            local.seq = seq;
            local.synth.psdu.clear();
            std::string ferr;
            const TxFrameStatus st = cfg_.frame_source->next_frame(seq, local,
                                                                   ferr);

            {
                std::unique_lock<std::mutex> lk(m);
                TxSlot& s = slots[idx];
                s.spec.seq = seq;
                s.spec.synth.mod_cfg = local.synth.mod_cfg;
                s.sfd_storage = local.synth.mod_cfg.sfd_mode
                    ? local.synth.mod_cfg.sfd_mode
                    : "ieee";
                s.spec.synth.mod_cfg.sfd_mode = s.sfd_storage.c_str();
                s.spec.synth.psdu.assign(local.synth.psdu.begin(), local.synth.psdu.end());
                s.spec.synth.append_fcs = local.synth.append_fcs;
                s.spec.synth.gain_mode = local.synth.gain_mode;
                s.spec.synth.amplitude_scale = local.synth.amplitude_scale;
                s.spec.synth.sc16_scale = local.synth.sc16_scale;
                s.spec.synth.nominal_peak = local.synth.nominal_peak;
                s.spec.synth.digital_cfo_hz = local.synth.digital_cfo_hz;
                s.spec.pri_ticks_override = local.pri_ticks_override;
                s.spec.center_freq_hz_override =
                    local.center_freq_hz_override;

                if (st == TxFrameStatus::Ready) {
                    work.push_back(idx);
                    cv_work.notify_one();
                } else if (st == TxFrameStatus::SkipSlot) {
                    s.skip = true;
                    s.state = TxSlot::State::Ready;
                    cv_ready.notify_all();
                    ++stats_out.frames_skipped;
                } else if (st == TxFrameStatus::EndOfStream) {
                    s.state = TxSlot::State::Free;
                    producer_done = true;
                    produced_end = seq;
                    cv_ready.notify_all();
                    cv_space.notify_all();
                    break;
                } else {
                    s.error = ferr.empty() ? "frame source error" : ferr;
                    s.state = TxSlot::State::Ready;
                    producer_done = true;
                    produced_end = seq + 1;
                    cv_ready.notify_all();
                    cv_space.notify_all();
                    break;
                }
                if (st == TxFrameStatus::Ready) {
                    produced_end = seq + 1;
                    ++stats_out.frames_generated;
                } else {
                    produced_end = seq + 1;
                }
            }
            ++seq;
        }

        {
            std::unique_lock<std::mutex> lk(m);
            producer_done = true;
            produced_end = std::max<uint64_t>(produced_end, seq);
            cv_ready.notify_all();
            cv_space.notify_all();
            cv_work.notify_all();
        }
    });

    // ---- synthesis workers ----
    std::vector<std::thread> workers;
    workers.reserve(cfg_.synth_workers);
    for (size_t w = 0; w < cfg_.synth_workers; ++w) {
        workers.emplace_back([&, w]() {
            TxFrameScheduleSpec local;
            local.synth.psdu.reserve(127);
            while (true) {
                size_t idx = 0;
                {
                    std::unique_lock<std::mutex> lk(m);
                    cv_work.wait_for(lk, std::chrono::milliseconds(10), [&] {
                        return abort.load() || !work.empty() ||
                               (producer_done && work.empty());
                    });
                    if (work.empty()) {
                        if (abort.load() || producer_done)
                            break;
                        continue;
                    }
                    idx = work.front();
                    work.pop_front();
                    TxSlot& s = slots[idx];
                    local.seq = s.seq;
                    local.synth.mod_cfg = s.spec.synth.mod_cfg;
                    local.synth.psdu.assign(s.spec.synth.psdu.begin(), s.spec.synth.psdu.end());
                    local.synth.append_fcs = s.spec.synth.append_fcs;
                    local.synth.gain_mode = s.spec.synth.gain_mode;
                    local.synth.amplitude_scale = s.spec.synth.amplitude_scale;
                    local.synth.sc16_scale = s.spec.synth.sc16_scale;
                    local.synth.nominal_peak = s.spec.synth.nominal_peak;
                    local.synth.digital_cfo_hz = s.spec.synth.digital_cfo_hz;
                    local.pri_ticks_override = s.spec.pri_ticks_override;
                    local.center_freq_hz_override =
                        s.spec.center_freq_hz_override;
                }

                openuwb::hrp::tx::SynthDiagnostics bstats;
                std::string berr;
                const bool ok = builders[w]->synthesize_split(
                    local.synth, slots[idx].split_wave, &bstats, &berr);

                {
                    std::unique_lock<std::mutex> lk(m);
                    TxSlot& s = slots[idx];
                    s.synth_us = bstats.synth.synth_us;
                    s.build_us = bstats.build_us;
                    s.event_gen_us = bstats.event_gen_us;
                    s.profile = bstats.synth.profile;
                    s.events = bstats.synth.events;
                    s.prefix_samples = bstats.synth.prefix_samples;
                    s.used_sparse = bstats.used_sparse;
                    s.fallback_legacy = bstats.fallback_legacy;
                    s.prefix_hit = bstats.synth.prefix_hit;
                    if (!ok && s.error.empty())
                        s.error = berr.empty() ? "frame synthesis failed"
                                               : berr;
                    s.state = TxSlot::State::Ready;
                    cv_ready.notify_all();
                }
            }
        });
    }

    // ---- send thread (this thread) ----
    std::array<radio::BurstFragment, support::kBurstMaxFragmentsPerBurst> frags{};
    std::array<radio::TxBurstFragment, support::kBurstMaxFragmentsPerBurst>
        multi_frags{};

    support::BurstScheduleGrid grid(sched_prep);
    bool grid_valid = false;
    bool have_last_tx = false;
    int64_t last_tx = 0;
    double current_freq = cfg_.burst.channels.empty()
        ? 0.0
        : cfg_.burst.channels[0].center_freq_hz;
    bool finish = false;
    uint64_t seq = 0;

    // Optional low-jitter device-time extrapolation.  Disabled by default for
    // Fake/File backends, whose device time only moves on send_burst.
    int64_t anchor_ticks = backend->device_time_ticks();
    SteadyClock::time_point anchor_time = SteadyClock::now();
    const int64_t resync_ticks =
        safe_switch_period_ticks(cfg_.resync_period_s, rate_hz);

    auto now_estimate = [&]() -> int64_t {
        if (!cfg_.estimate_device_time)
            return backend->device_time_ticks();
        const auto t = SteadyClock::now();
        const int64_t elapsed_ticks = static_cast<int64_t>(
            std::llround(std::chrono::duration<double>(t - anchor_time).count() *
                         rate_hz));
        if (resync_ticks > 0 && elapsed_ticks >= resync_ticks) {
            anchor_ticks = backend->device_time_ticks();
            anchor_time = t;
            return anchor_ticks;
        }
        return anchor_ticks + elapsed_ticks;
    };

    // Scatter-gather fragment assembly.  The prefix snapshot is sliced first,
    // then the dynamic tail, so the sender never copies the SYNC+SFD+STS
    // waveform.  All fragments must fit the fixed backend arrays.
    const uint64_t frag_max = max_frag;
    auto build_split_fragments = [&](const openuwb::hrp::tx::SplitWaveform& split,
                                     bool timed,
                                     int64_t tx_ticks,
                                     size_t& n_frags_out,
                                     uint64_t& total_samps_out,
                                     std::string& ferr) -> bool {
        const size_t prefix_len = split.prefix_ref
            ? split.prefix_ref->prefix_samples
            : 0;
        const size_t prefix_cap =
            split.prefix_ref ? split.prefix_ref->sc16.size() : 0;
        if (prefix_len > prefix_cap) {
            ferr = "prefix snapshot shorter than prefix_samples";
            return false;
        }
        const size_t tail_len = split.tail_sc16.size();
        const uint64_t total_samps = split.total_samples;
        if (total_samps != static_cast<uint64_t>(prefix_len) + tail_len) {
            ferr = "split waveform length mismatch";
            return false;
        }

        const uint64_t n_prefix = (prefix_len == 0)
            ? 0
            : (static_cast<uint64_t>(prefix_len) + frag_max - 1) / frag_max;
        const uint64_t n_tail = (tail_len == 0)
            ? 0
            : (static_cast<uint64_t>(tail_len) + frag_max - 1) / frag_max;
        const uint64_t n_total = n_prefix + n_tail;
        if (n_total == 0 ||
            n_total > static_cast<uint64_t>(support::kBurstMaxFragmentsPerBurst)) {
            ferr = "burst fragment count exceeds support::kBurstMaxFragmentsPerBurst";
            return false;
        }

        const int16_t* prefix_ptr = (prefix_len > 0)
            ? reinterpret_cast<const int16_t*>(split.prefix_ref->sc16.data())
            : nullptr;
        const int16_t* tail_ptr = (tail_len > 0)
            ? reinterpret_cast<const int16_t*>(split.tail_sc16.data())
            : nullptr;

        const size_t n_frags = static_cast<size_t>(n_total);
        for (size_t i = 0; i < n_frags; ++i) {
            const int16_t* src = nullptr;
            uint64_t offset = 0;
            uint64_t cnt = 0;
            if (static_cast<uint64_t>(i) < n_prefix) {
                offset = static_cast<uint64_t>(i) * frag_max;
                cnt = std::min<uint64_t>(
                    frag_max,
                    static_cast<uint64_t>(prefix_len) - offset);
                src = prefix_ptr + 2 * offset;
            } else {
                const uint64_t j =
                    static_cast<uint64_t>(i) - n_prefix;
                const uint64_t off = j * frag_max;
                cnt = std::min<uint64_t>(
                    frag_max,
                    static_cast<uint64_t>(tail_len) - off);
                offset = static_cast<uint64_t>(prefix_len) + off;
                src = tail_ptr + 2 * off;
            }
            unsigned flags = 0;
            if (i == 0) {
                flags |= radio::kFlagStartOfBurst;
                if (timed)
                    flags |= radio::kFlagTimeSpec;
            }
            if (i + 1 == n_frags)
                flags |= radio::kFlagEndOfBurst;

            if (n_ch == 1) {
                frags[i].tx_data = src;
                frags[i].rx_data = nullptr;
                frags[i].offset = offset;
                frags[i].count = cnt;
                frags[i].flags = flags;
                frags[i].device_ticks = (i == 0 && timed) ? tx_ticks : 0;
            } else {
                multi_frags[i].offset = offset;
                multi_frags[i].count = cnt;
                multi_frags[i].flags = flags;
                multi_frags[i].device_ticks = (i == 0 && timed) ? tx_ticks : 0;
                for (size_t c = 0; c < n_ch; ++c)
                    multi_frags[i].tx_data[c] = src;
            }
        }

        n_frags_out = n_frags;
        total_samps_out = total_samps;
        return true;
    };

    while (!finish) {
        if (stop_requested() ||
            backend->stop_requested())
            break;

        const size_t idx = static_cast<size_t>(seq % depth);
        bool have_frame = false;
        bool skip_frame = false;
        std::string frame_error;
        {
            std::unique_lock<std::mutex> lk(m);
            while (true) {
                if (stop_requested() ||
                    backend->stop_requested() || abort.load()) {
                    finish = true;
                    break;
                }
                if (slots[idx].state == TxSlot::State::Ready &&
                    slots[idx].seq == seq) {
                    have_frame = true;
                    break;
                }
                if (producer_done && seq >= produced_end) {
                    finish = true;
                    break;
                }
                cv_ready.wait_for(lk, std::chrono::milliseconds(10));
            }
            if (finish)
                break;
            if (have_frame) {
                skip_frame = slots[idx].skip;
                frame_error = slots[idx].error;
            }
        }
        if (!have_frame)
            break;

        if (!frame_error.empty()) {
            {
                std::unique_lock<std::mutex> lk(m);
                slots[idx].state = TxSlot::State::Free;
                cv_space.notify_all();
            }
            error = frame_error;
            abort.store(true);
            break;
        }

        if (skip_frame) {
            {
                std::unique_lock<std::mutex> lk(m);
                slots[idx].state = TxSlot::State::Free;
                cv_space.notify_all();
            }
            ++seq;
            continue;
        }

        TxSlot& slot = slots[idx];
        if (slot.split_wave.total_samples == 0) {
            std::unique_lock<std::mutex> lk(m);
            slot.state = TxSlot::State::Free;
            cv_space.notify_all();
            error = "synthesized frame is empty";
            abort.store(true);
            break;
        }

        // Per-frame tuning, only when the requested frequency really changes.
        if (slot.spec.center_freq_hz_override > 0.0 &&
            std::fabs(slot.spec.center_freq_hz_override - current_freq) > 1.0) {
            double actual = current_freq;
            std::string terr;
            const auto tst = backend->tune_channel(
                0, slot.spec.center_freq_hz_override, actual, terr);
            if (tst != radio::BurstStatus::Ok) {
                std::unique_lock<std::mutex> lk(m);
                slot.state = TxSlot::State::Free;
                cv_space.notify_all();
                error = terr.empty() ? "tune_channel failed" : terr;
                abort.store(true);
                break;
            }
            current_freq = actual;
            ++stats_out.tunes;
            grid_valid = false;
            have_last_tx = false;
            anchor_ticks = backend->device_time_ticks();
            anchor_time = SteadyClock::now();
        }

        int64_t tx_ticks = 0;
        bool timed = cfg_.burst.timed_mode;
        if (timed) {
            const int64_t now = now_estimate();
            if (slot.spec.pri_ticks_override > 0) {
                const int64_t base = have_last_tx ? last_tx : now;
                tx_ticks = std::max<int64_t>(
                    base + slot.spec.pri_ticks_override, now + lead_ticks);
                grid_valid = false;
            } else {
                if (!grid_valid) {
                    const int64_t base = have_last_tx ? last_tx : now;
                    const int64_t t0 = have_last_tx
                        ? std::max<int64_t>(base + global_pri, now + lead_ticks)
                        : std::max<int64_t>(now + arm_ticks,
                                            now + lead_ticks);
                    if (!grid.arm(t0, seq)) {
                        std::unique_lock<std::mutex> lk(m);
                        slot.state = TxSlot::State::Free;
                        cv_space.notify_all();
                        error = "failed to arm TX BurstScheduleGrid";
                        abort.store(true);
                        break;
                    }
                    grid_valid = true;
                }
                support::ScheduledBurstSlot eslot;
                const auto st = grid.next_schedule(now, eslot);
                if (st == support::BurstScheduleStatus::SkipLimitExceeded ||
                    st == support::BurstScheduleStatus::GridOverflow ||
                    st == support::BurstScheduleStatus::NotArmed) {
                    std::unique_lock<std::mutex> lk(m);
                    slot.state = TxSlot::State::Free;
                    cv_space.notify_all();
                    error = "BurstScheduleGrid schedule failure";
                    abort.store(true);
                    break;
                }
                stats_out.skipped_slots += eslot.skipped;
                tx_ticks = eslot.t_tx_whole;
            }
            if (tx_ticks <= now) {
                tx_ticks = now + lead_ticks;
                grid_valid = false;
            }
        }

        uint64_t total_samps = 0;
        size_t n_frags = 0;
        {
            std::string ferr;
            if (!build_split_fragments(slot.split_wave, timed, tx_ticks,
                                       n_frags, total_samps, ferr)) {
                std::unique_lock<std::mutex> lk(m);
                slot.state = TxSlot::State::Free;
                cv_space.notify_all();
                error = ferr.empty() ? "burst fragment assembly failed"
                                     : ferr;
                abort.store(true);
                break;
            }
        }

        openuwb::radio::TxSendRequest req;
        req.schedule_index = seq;
        req.timed = timed;
        req.tx_ticks = tx_ticks;
        req.total_samples = total_samps;
        req.channel_count = n_ch;
        req.fragments = (n_ch == 1) ? frags.data() : nullptr;
        req.multi_fragments = (n_ch > 1) ? multi_frags.data() : nullptr;
        req.fragment_count = n_frags;

        openuwb::radio::TxSendResult res;
        ++stats_out.pulses_attempted;
        const auto bst = backend->send_burst(req, res);

        {
            std::unique_lock<std::mutex> lk(m);
            stats_out.frames_fallback_legacy += slot.fallback_legacy ? 1 : 0;
            stats_out.prefix_snapshot_hits += slot.prefix_hit ? 1 : 0;
            stats_out.synth_us_total += static_cast<uint64_t>(slot.synth_us);
            stats_out.build_us_total += slot.build_us;
            stats_out.event_gen_us_total += slot.event_gen_us;
            stats_out.events_total += slot.events;
            stats_out.prefix_samples_total += slot.prefix_samples;
            accumulate_profile(stats_out.profile_total, slot.profile);
            const uint64_t us = static_cast<uint64_t>(slot.synth_us);
            stats_out.synth_us_max = std::max(stats_out.synth_us_max, us);
            stats_out.synth_us_min =
                (stats_out.synth_us_min == 0)
                    ? us
                    : std::min(stats_out.synth_us_min, us);
            size_t depth_now = 0;
            for (const auto& s : slots) {
                if (s.state != TxSlot::State::Free)
                    ++depth_now;
            }
            stats_out.slot_pool_max_depth =
                std::max<uint64_t>(stats_out.slot_pool_max_depth, depth_now);
            if (stats_out.burst_samples == 0)
                stats_out.burst_samples = total_samps;
            // The burst is fully consumed; drop this slot's extra snapshot
            // reference so an already-evicted prefix can return to the synth's
            // in-flight pool before the slot is reused.
            slot.split_wave.prefix_ref.reset();
            slot.state = TxSlot::State::Free;
            cv_space.notify_all();
        }

        if (bst == radio::BurstStatus::Ok ||
            bst == radio::BurstStatus::PartialHandled) {
            ++stats_out.pulses_sent;
            stats_out.total_samples_sent += res.samples_sent;
            if (timed) {
                last_tx = tx_ticks;
                have_last_tx = true;
            }
        } else if (bst == radio::BurstStatus::StopDuringIo) {
            break;
        } else {
            ++stats_out.pulses_failed;
            if (bst == radio::BurstStatus::LateCommand)
                ++stats_out.late_commands;
            if (timed)
                grid_valid = false;
        }
        ++seq;
    }

    abort.store(true);
    cfg_.frame_source->request_stop();
    {
        std::unique_lock<std::mutex> lk(m);
        cv_space.notify_all();
        cv_work.notify_all();
        cv_ready.notify_all();
    }
    if (producer.joinable())
        producer.join();
    for (auto& t : workers) {
        if (t.joinable())
            t.join();
    }

    stats_out.elapsed_s = elapsed_s();
    stats_out.tx_async = backend->tx_async_counts();
    return error.empty();
}

} } // namespace runtime::tx
} // namespace openuwb
