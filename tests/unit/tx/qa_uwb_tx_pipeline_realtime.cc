/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for the real-time TX pipeline (TxSlotPool + synthesis workers + ordered
 * send) and for the static single-buffer fast path.
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/tx/detail/sparse_synth.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/radio/fake_tx_burst_sink.h>
#include <openuwb/runtime/tx/tx_frame_source.h>
#include <openuwb/runtime/tx/tx_engine.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace openuwb;

namespace {

openuwb::runtime::tx::TxEngineConfig make_base_cfg()
{
    openuwb::runtime::tx::TxEngineConfig cfg;
    cfg.waveform.native_rate_hz = support::kNativeRate737p28MHz;
    cfg.waveform.mod_cfg.code_index = 10;
    cfg.waveform.mod_cfg.sync_repetitions = 16;
    cfg.waveform.mod_cfg.sfd_mode = "4z2";
    cfg.waveform.psdu = {0x01, 0x02, 0x03, 0x04};
    cfg.burst.rate_hz = support::kNativeRate737p28MHz;
    cfg.burst.timed_mode = true;
    cfg.burst.max_fragment_size = 32768;
    cfg.burst.channels.push_back(
        radio::UhdTxChannelConfig{0, "TX/RX0", 40.0, 6489.6e6});
    cfg.scheduler.pri_num = 368640; // 0.5 ms @ 737.28 MS/s
    cfg.scheduler.pri_den = 1;
    cfg.scheduler.pre_guard_ticks = 0;
    cfg.arm_delay_s = 0.001;
    cfg.slot_depth = 4;
    cfg.synth_workers = 2;
    return cfg;
}

class SkipSource : public openuwb::runtime::tx::ITxFrameSource {
public:
    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override { return 200000; }
    bool prepare(std::string&) override { prepared_ = true; return true; }
    openuwb::runtime::tx::TxFrameStatus next_frame(uint64_t seq,
                                 openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                 std::string&) override
    {
        if (seq == 0 || seq == 2) {
            out.seq = seq;
            out.synth.mod_cfg.code_index = 10;
            out.synth.mod_cfg.sync_repetitions = 16;
            out.synth.mod_cfg.sfd_mode = "4z2";
            out.synth.psdu.assign({0x10, 0x20, 0x30, 0x40});
            out.synth.append_fcs = true;
            out.synth.gain_mode = hrp::tx::GainMode::FixedNominal;
            return openuwb::runtime::tx::TxFrameStatus::Ready;
        }
        if (seq == 1)
            return openuwb::runtime::tx::TxFrameStatus::SkipSlot;
        return openuwb::runtime::tx::TxFrameStatus::EndOfStream;
    }

private:
    bool prepared_ = false;
};

} // namespace

BOOST_AUTO_TEST_SUITE(tx_pipeline_realtime)

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_schedule_varying_frames)
{
    openuwb::runtime::tx::TxScheduleConfig sc;
    sc.base_mod_cfg.code_index = 10;
    sc.base_mod_cfg.sync_repetitions = 16;
    sc.base_mod_cfg.sfd_mode = "4z2";
    sc.base_psdu = {0xA0, 0xA1, 0xA2, 0xA3};
    sc.code_seq = {9, 10, 11, 12};
    sc.sync_seq = {16, 64};
    sc.pri_ms_seq = {0.5, 0.5, 0.5, 0.5};
    sc.native_rate_hz = support::kNativeRate737p28MHz;

    auto cfg = make_base_cfg();
    cfg.max_pulses = 4;
    cfg.frame_source = std::make_shared<openuwb::runtime::tx::ScheduleFrameSource>(sc);

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    bcfg.device_time_start = 1000;
    bcfg.device_time_auto_advance = cfg.scheduler.pri_num;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    BOOST_CHECK_EQUAL(stats.pulses_attempted, 4u);
    BOOST_CHECK_EQUAL(stats.pulses_sent, 4u);
    BOOST_CHECK_EQUAL(stats.pulses_failed, 0u);
    BOOST_CHECK_EQUAL(stats.frames_generated, 4u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, 4u);
    BOOST_CHECK_EQUAL(stats.frames_fallback_legacy, 0u);
    BOOST_CHECK_GT(stats.slot_pool_max_depth, 0u);

    const auto recs = backend.records();
    BOOST_REQUIRE_EQUAL(recs.size(), 4u);
    for (size_t i = 0; i < recs.size(); ++i) {
        BOOST_CHECK_EQUAL(recs[i].schedule_index, i);
        BOOST_CHECK_GT(recs[i].samples_sent, 0u);
        if (i > 0)
            BOOST_CHECK_EQUAL(recs[i].tx_ticks - recs[i - 1].tx_ticks,
                              cfg.scheduler.pri_num);
    }
}

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_dynamic_seq_untimed)
{
    openuwb::runtime::tx::DynamicSeqFrameSourceConfig dc;
    dc.mod_cfg.code_index = 10;
    dc.mod_cfg.sync_repetitions = 16;
    dc.mod_cfg.sfd_mode = "4z2";
    dc.psdu = {0, 0, 0, 0, 0x55};
    dc.gain_mode = hrp::tx::GainMode::FixedNominal;

    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = false;
    cfg.max_pulses = 3;
    cfg.slot_depth = 2;
    cfg.synth_workers = 1;
    cfg.frame_source = std::make_shared<openuwb::runtime::tx::DynamicSeqFrameSource>(dc);

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    BOOST_CHECK_EQUAL(stats.pulses_sent, 3u);
    BOOST_CHECK_EQUAL(stats.frames_generated, 3u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, 3u);
    const auto recs = backend.records();
    BOOST_REQUIRE_EQUAL(recs.size(), 3u);
    for (const auto& r : recs) {
        BOOST_CHECK(!r.timed);
        BOOST_CHECK_GT(r.samples_sent, 0u);
        BOOST_REQUIRE_EQUAL(r.stitched_ch.size(), 1u);
        BOOST_CHECK_GT(r.stitched_ch[0].size(), 0u);
    }
}

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_skip_and_eos)
{
    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = false;
    cfg.max_pulses = 0;
    cfg.frame_source = std::make_shared<SkipSource>();

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    BOOST_CHECK_EQUAL(stats.pulses_sent, 2u);
    BOOST_CHECK_EQUAL(stats.frames_generated, 2u);
    BOOST_CHECK_EQUAL(stats.frames_skipped, 1u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, 2u);
}

BOOST_AUTO_TEST_CASE(tx_pipeline_static_source_fast_path)
{
    openuwb::runtime::tx::StaticFrameSourceConfig sc;
    sc.mod_cfg.code_index = 10;
    sc.mod_cfg.sync_repetitions = 16;
    sc.mod_cfg.sfd_mode = "4z2";
    sc.psdu = {0xDE, 0xAD, 0xBE, 0xEF};
    sc.gain_mode = hrp::tx::GainMode::AutoPeak;

    auto cfg = make_base_cfg();
    cfg.max_pulses = 2;
    cfg.frame_source = std::make_shared<openuwb::runtime::tx::StaticFrameSource>(sc);

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    bcfg.device_time_start = 500;
    bcfg.device_time_auto_advance = cfg.scheduler.pri_num;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    BOOST_CHECK_EQUAL(stats.pulses_sent, 2u);
    BOOST_CHECK_EQUAL(stats.pulses_failed, 0u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, 2u);
    BOOST_CHECK_GT(stats.burst_samples, 0u);
}

// ===========================================================================
// Wave 2: split (zero-copy prefix) waveform builder + scatter-gather sender.
// ===========================================================================

namespace {

openuwb::hrp::tx::SynthConfig make_builder_cfg(size_t sync_reps)
{
    openuwb::hrp::tx::SynthConfig cfg;
    cfg.native_rate_hz = support::kNativeRate737p28MHz;
    cfg.mod_cfg.code_index = 10;
    cfg.mod_cfg.sync_repetitions = sync_reps;
    cfg.mod_cfg.sfd_mode = "4z2";
    cfg.psdu = {0x11, 0x22, 0x33, 0x44, 0x55};
    std::string err;
    const std::string taps =
        runtime::resolve_tx_resampler_taps(cfg.native_rate_hz);
    if (!taps.empty())
        runtime::load_binary_vector(taps, cfg.resampler_taps, err);
    return cfg;
}

openuwb::hrp::tx::FrameSynthSpec make_fixed_nominal_spec(const openuwb::hrp::tx::ModConfig& mod_cfg,
                                        const std::vector<uint8_t>& psdu,
                                        openuwb::hrp::tx::PulseShape shape)
{
    openuwb::hrp::tx::FrameSynthSpec spec;
    spec.mod_cfg = mod_cfg;
    spec.mod_cfg.pulse.shape = shape;
    spec.psdu = psdu;
    spec.append_fcs = true;
    spec.gain_mode = hrp::tx::GainMode::FixedNominal;
    spec.nominal_peak = 0.8f;
    spec.amplitude_scale = 1.0f;
    return spec;
}

/// prefix_ref->sc16[0 .. prefix_samples) ++ tail_sc16
std::vector<std::complex<int16_t>> concat_split(const openuwb::hrp::tx::SplitWaveform& w)
{
    std::vector<std::complex<int16_t>> out;
    if (w.prefix_ref) {
        if (w.prefix_ref->prefix_samples > w.prefix_ref->sc16.size())
            return {};
        out.insert(out.end(), w.prefix_ref->sc16.begin(),
                   w.prefix_ref->sc16.begin() + w.prefix_ref->prefix_samples);
    }
    out.insert(out.end(), w.tail_sc16.begin(), w.tail_sc16.end());
    return out;
}

struct ScopedTxSparseScalar {
    ScopedTxSparseScalar() { hrp::tx::detail::set_sparse_simd_disabled(1); }
    ~ScopedTxSparseScalar() { hrp::tx::detail::set_sparse_simd_disabled(0); }
    ScopedTxSparseScalar(const ScopedTxSparseScalar&) = delete;
    ScopedTxSparseScalar& operator=(const ScopedTxSparseScalar&) = delete;
};

uint64_t fnv1a_update(uint64_t h, const uint8_t* p, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= 1099511628211ull;
    }
    return h;
}

struct CapturedFragment {
    uint64_t offset = 0;
    uint64_t count = 0;
    unsigned flags = 0;
    int64_t device_ticks = 0;
};

struct CapturedBurst {
    uint64_t schedule_index = 0;
    bool timed = false;
    int64_t tx_ticks = 0;
    uint64_t total_samples = 0;
    uint64_t sample_hash = 0;
    std::vector<CapturedFragment> fragments;
    std::vector<int16_t> samples; // channel 0 stream, only for captured bursts
};

/// Minimal TX backend that validates the burst fragment contract and optionally
/// keeps the channel-0 SC16 stream of selected bursts.
class FragmentCaptureBackend : public openuwb::radio::ITxBurstSink {
public:
    explicit FragmentCaptureBackend(std::vector<uint64_t> capture_indices)
        : capture_(std::move(capture_indices))
    {
    }

    bool prepare(std::string&) override
    {
        std::lock_guard<std::mutex> lk(m_);
        prepared_ = true;
        stop_.store(false, std::memory_order_release);
        bursts_.clear();
        errors_.clear();
        acks_ = 0;
        device_ticks_.store(0, std::memory_order_relaxed);
        return true;
    }

    radio::BurstStatus send_burst(const openuwb::radio::TxSendRequest& req,
                                 openuwb::radio::TxSendResult& out) override
    {
        out = openuwb::radio::TxSendResult{};
        out.schedule_index = req.schedule_index;
        out.tx_ticks = req.tx_ticks;
        out.samples_requested = req.total_samples;

        std::lock_guard<std::mutex> lk(m_);
        auto fail = [&](const char* msg) {
            errors_.push_back(std::string("seq ") +
                              std::to_string(req.schedule_index) + ": " + msg);
            out.status = radio::BurstStatus::BrokenChain;
            out.error = msg;
            return out.status;
        };
        if (!prepared_)
            return fail("backend not prepared");
        if (stop_.load(std::memory_order_acquire))
            return fail("stop requested");
        if (req.channel_count == 0 ||
            req.channel_count > radio::kEchoMaxTxChannels ||
            req.fragment_count == 0)
            return fail("invalid channel/fragment count");
        if (req.channel_count == 1 && !req.fragments)
            return fail("missing fragments");
        if (req.channel_count > 1 && !req.multi_fragments)
            return fail("missing multi_fragments");

        CapturedBurst b;
        b.schedule_index = req.schedule_index;
        b.timed = req.timed;
        b.tx_ticks = req.tx_ticks;
        b.total_samples = req.total_samples;
        b.fragments.reserve(req.fragment_count);
        const bool capture =
            std::find(capture_.begin(), capture_.end(), req.schedule_index) !=
            capture_.end();
        if (capture)
            b.samples.reserve(static_cast<size_t>(req.total_samples) * 2u);

        uint64_t hash = 1469598103934665603ull;
        uint64_t expected_offset = 0;
        for (size_t i = 0; i < req.fragment_count; ++i) {
            uint64_t count = 0;
            uint64_t offset = 0;
            unsigned flags = 0;
            int64_t device_ticks = 0;
            const int16_t* ptr = nullptr;
            if (req.channel_count == 1) {
                const radio::BurstFragment& f = req.fragments[i];
                count = f.count;
                offset = f.offset;
                flags = f.flags;
                device_ticks = f.device_ticks;
                ptr = f.tx_data;
            } else {
                const radio::TxBurstFragment& f = req.multi_fragments[i];
                count = f.count;
                offset = f.offset;
                flags = f.flags;
                device_ticks = f.device_ticks;
                ptr = f.tx_data[0];
            }
            if (count == 0)
                return fail("zero-length fragment");
            if (!ptr)
                return fail("null tx_data");
            if (offset != expected_offset)
                return fail("non-contiguous fragment offset");
            expected_offset += count;
            if (i == 0) {
                if (!(flags & radio::kFlagStartOfBurst))
                    return fail("first fragment missing StartOfBurst");
                if (req.timed && !(flags & radio::kFlagTimeSpec))
                    return fail("first fragment missing TimeSpec");
                if (req.timed && device_ticks != req.tx_ticks)
                    return fail("first fragment device_ticks mismatch");
            } else {
                if (flags & radio::kFlagStartOfBurst)
                    return fail("StartOfBurst on non-first fragment");
                if (device_ticks != 0)
                    return fail("device_ticks on non-first fragment");
            }
            if (i + 1 == req.fragment_count) {
                if (!(flags & radio::kFlagEndOfBurst))
                    return fail("last fragment missing EndOfBurst");
            } else if (flags & radio::kFlagEndOfBurst) {
                return fail("EndOfBurst on non-last fragment");
            }

            hash = fnv1a_update(
                hash, reinterpret_cast<const uint8_t*>(ptr),
                static_cast<size_t>(count) * 2u * sizeof(int16_t));
            if (capture)
                b.samples.insert(b.samples.end(), ptr, ptr + count * 2);

            b.fragments.push_back(CapturedFragment{offset, count, flags,
                                                   device_ticks});
        }
        if (expected_offset != req.total_samples)
            return fail("fragment sum != total_samples");

        b.sample_hash = hash;
        ++acks_;
        out.samples_sent = req.total_samples;
        out.wire_samples_requested = req.total_samples * req.channel_count;
        out.wire_samples_sent = out.samples_sent * req.channel_count;
        out.status = radio::BurstStatus::Ok;
        bursts_.push_back(std::move(b));
        return out.status;
    }

    bool wait_burst_ack(uint64_t, uint64_t, radio::BurstStatus& out_status,
                        std::string& error) override
    {
        error.clear();
        out_status = radio::BurstStatus::Ok;
        return true;
    }

    radio::BurstStatus tune_channel(size_t logical_channel, double hz,
                                   double& actual_hz, std::string&) override
    {
        std::lock_guard<std::mutex> lk(m_);
        if (logical_channel >= radio::kEchoMaxTxChannels)
            return radio::BurstStatus::BackendError;
        last_freq_ = hz;
        actual_hz = hz;
        return radio::BurstStatus::Ok;
    }

    int64_t device_time_ticks() const override
    {
        return device_ticks_.load(std::memory_order_relaxed);
    }

    radio::TxAsyncCounts tx_async_counts() const override
    {
        std::lock_guard<std::mutex> lk(m_);
        radio::TxAsyncCounts c;
        c.ack = acks_;
        return c;
    }

    void request_stop() override { stop_.store(true, std::memory_order_release); }
    bool stop_requested() const override
    {
        return stop_.load(std::memory_order_acquire);
    }

    std::vector<CapturedBurst> bursts() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return bursts_;
    }
    std::vector<std::string> errors() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return errors_;
    }

private:
    std::vector<uint64_t> capture_;
    mutable std::mutex m_;
    bool prepared_ = false;
    std::atomic<bool> stop_{ false };
    std::atomic<int64_t> device_ticks_{ 0 };
    double last_freq_ = 6489.6e6;
    uint64_t acks_ = 0;
    std::vector<CapturedBurst> bursts_;
    std::vector<std::string> errors_;
};

/// Deterministic code-hopping source.  nominal_peak is explicit so every
/// worker builder uses the same scale and identical specs are byte-identical.
class CyclingCodeFrameSource : public openuwb::runtime::tx::ITxFrameSource {
public:
    CyclingCodeFrameSource(std::vector<size_t> codes, size_t sync_reps,
                           std::vector<uint8_t> psdu, size_t frames)
        : codes_(std::move(codes)), sync_(sync_reps),
          psdu_(std::move(psdu)), frames_(frames)
    {
    }

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override { return 1200000; }
    bool prepare(std::string&) override { return true; }

    openuwb::runtime::tx::TxFrameStatus next_frame(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                 std::string&) override
    {
        if (seq >= frames_)
            return openuwb::runtime::tx::TxFrameStatus::EndOfStream;
        out.seq = seq;
        out.synth.mod_cfg.code_index = codes_[seq % codes_.size()];
        out.synth.mod_cfg.sync_repetitions = sync_;
        out.synth.mod_cfg.sfd_mode = "4z2";
        out.synth.mod_cfg.insert_sts = false;
        out.synth.mod_cfg.peak_amplitude = 0.8f;
        out.synth.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Legacy;
        out.synth.psdu.assign(psdu_.begin(), psdu_.end());
        out.synth.append_fcs = true;
        out.synth.gain_mode = hrp::tx::GainMode::FixedNominal;
        out.synth.nominal_peak = 0.8f;
        out.synth.amplitude_scale = 1.0f;
        out.synth.sc16_scale = 0.0f;
        out.synth.digital_cfo_hz = 0.0;
        out.pri_ticks_override = 0;
        out.center_freq_hz_override = 0.0;
        return openuwb::runtime::tx::TxFrameStatus::Ready;
    }

private:
    std::vector<size_t> codes_;
    size_t sync_ = 1024;
    std::vector<uint8_t> psdu_;
    size_t frames_ = 0;
};

} // namespace

BOOST_AUTO_TEST_CASE(tx_pipeline_build_frame_split_bit_exact)
{
    const openuwb::hrp::tx::PulseShape shapes[] = {openuwb::hrp::tx::PulseShape::Legacy,
                                      openuwb::hrp::tx::PulseShape::Gaussian};
    for (openuwb::hrp::tx::PulseShape shape : shapes) {
        auto cfg = make_builder_cfg(16);
        openuwb::hrp::tx::WaveformSynthesizer full(cfg);
        openuwb::hrp::tx::WaveformSynthesizer split(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(full.prepare(err), err);
        BOOST_REQUIRE_MESSAGE(split.prepare(err), err);
        BOOST_REQUIRE(full.sparse_synth_enabled());
        BOOST_REQUIRE(split.sparse_synth_enabled());

        const openuwb::hrp::tx::FrameSynthSpec spec =
            make_fixed_nominal_spec(cfg.mod_cfg, cfg.psdu, shape);

        // Warm-up on both builders (FixedNominal reference + prefix seeding).
        std::vector<std::complex<int16_t>> warm;
        openuwb::hrp::tx::SplitWaveform warm_split;
        openuwb::hrp::tx::SynthDiagnostics warm_stats;
        BOOST_REQUIRE_MESSAGE(full.synthesize(spec, warm, &warm_stats, nullptr, &err),
                              err);
        BOOST_REQUIRE_MESSAGE(
            split.synthesize_split(spec, warm_split, &warm_stats, &err), err);
        BOOST_REQUIRE(warm_split.prefix_ref);
        const hrp::tx::PrefixSnapshot* first_prefix = warm_split.prefix_ref.get();

        std::vector<std::complex<int16_t>> ref;
        openuwb::hrp::tx::SplitWaveform out;
        openuwb::hrp::tx::SynthDiagnostics fstats;
        openuwb::hrp::tx::SynthDiagnostics sstats;
        BOOST_REQUIRE_MESSAGE(full.synthesize(spec, ref, &fstats, nullptr, &err), err);
        BOOST_REQUIRE_MESSAGE(split.synthesize_split(spec, out, &sstats, &err),
                              err);

        BOOST_CHECK(fstats.used_sparse);
        BOOST_CHECK(sstats.used_sparse);
        BOOST_CHECK(!sstats.fallback_legacy);
        BOOST_REQUIRE(out.prefix_ref);
        BOOST_CHECK_EQUAL(out.total_samples, ref.size());
        BOOST_CHECK_EQUAL(sstats.synth.prefix_samples,
                          out.prefix_ref->prefix_samples);
        const auto cat = concat_split(out);
        BOOST_REQUIRE_EQUAL(cat.size(), ref.size());
        BOOST_CHECK(cat == ref);

        // Identical frame again: reused snapshot, stable pointer, same bytes.
        openuwb::hrp::tx::SplitWaveform out2;
        openuwb::hrp::tx::SynthDiagnostics sstats2;
        BOOST_REQUIRE_MESSAGE(
            split.synthesize_split(spec, out2, &sstats2, &err), err);
        BOOST_CHECK(sstats2.synth.prefix_hit);
        BOOST_REQUIRE(out2.prefix_ref);
        BOOST_CHECK_EQUAL(out2.prefix_ref.get(), first_prefix);
        const auto cat2 = concat_split(out2);
        BOOST_REQUIRE_EQUAL(cat2.size(), ref.size());
        BOOST_CHECK(cat2 == ref);
    }
}

BOOST_AUTO_TEST_CASE(tx_pipeline_build_frame_split_scalar_parity)
{
    const openuwb::hrp::tx::PulseShape shapes[] = {openuwb::hrp::tx::PulseShape::Legacy,
                                      openuwb::hrp::tx::PulseShape::Gaussian};
    for (openuwb::hrp::tx::PulseShape shape : shapes) {
        auto cfg = make_builder_cfg(16);
        const openuwb::hrp::tx::FrameSynthSpec spec =
            make_fixed_nominal_spec(cfg.mod_cfg, cfg.psdu, shape);

        std::vector<std::complex<int16_t>> simd_out;
        {
            openuwb::hrp::tx::WaveformSynthesizer b(cfg);
            std::string err;
            BOOST_REQUIRE_MESSAGE(b.prepare(err), err);
            openuwb::hrp::tx::SplitWaveform out;
            BOOST_REQUIRE_MESSAGE(b.synthesize_split(spec, out, nullptr, &err),
                                  err);
            BOOST_REQUIRE(out.prefix_ref);
            simd_out = concat_split(out);
            BOOST_REQUIRE(!simd_out.empty());
        }

        std::vector<std::complex<int16_t>> scalar_out;
        {
            ScopedTxSparseScalar guard;
            openuwb::hrp::tx::WaveformSynthesizer b(cfg);
            std::string err;
            BOOST_REQUIRE_MESSAGE(b.prepare(err), err);
            openuwb::hrp::tx::SplitWaveform out;
            BOOST_REQUIRE_MESSAGE(b.synthesize_split(spec, out, nullptr, &err),
                                  err);
            BOOST_REQUIRE(out.prefix_ref);
            scalar_out = concat_split(out);
        }

        BOOST_REQUIRE_EQUAL(scalar_out.size(), simd_out.size());
        BOOST_CHECK(scalar_out == simd_out);
    }
}

BOOST_AUTO_TEST_CASE(tx_pipeline_scatter_gather_fragment_boundary)
{
    constexpr size_t kFrames = 2;
    constexpr size_t kSync = 16;
    const std::vector<size_t> codes = {10};
    const std::vector<uint8_t> psdu = {0xB0, 0xB1, 0xB2, 0xB3};

    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = false;
    cfg.burst.max_fragment_size = 4096;
    cfg.slot_depth = 2;
    cfg.synth_workers = 2;
    cfg.max_pulses = kFrames;
    cfg.frame_source = std::make_shared<CyclingCodeFrameSource>(
        codes, kSync, psdu, kFrames);

    FragmentCaptureBackend backend({0, 1});
    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    for (const auto& e : backend.errors())
        BOOST_CHECK_MESSAGE(false, e);
    BOOST_REQUIRE(backend.errors().empty());
    BOOST_CHECK_EQUAL(stats.pulses_sent, kFrames);
    BOOST_CHECK_EQUAL(stats.pulses_failed, 0u);
    BOOST_CHECK_EQUAL(stats.frames_fallback_legacy, 0u);

    const auto bursts = backend.bursts();
    BOOST_REQUIRE_EQUAL(bursts.size(), kFrames);
    for (const auto& b : bursts) {
        BOOST_REQUIRE_GT(b.fragments.size(), 2u);
        BOOST_CHECK_EQUAL(b.fragments.front().offset, 0u);
        BOOST_CHECK(b.fragments.front().flags & radio::kFlagStartOfBurst);
        BOOST_CHECK(b.fragments.back().flags & radio::kFlagEndOfBurst);
        uint64_t acc = 0;
        for (const auto& f : b.fragments) {
            BOOST_CHECK_EQUAL(f.offset, acc);
            acc += f.count;
        }
        BOOST_CHECK_EQUAL(acc, b.total_samples);
    }

    // The reference split build exposes the exact prefix/tail boundary.
    auto ref_cfg = make_builder_cfg(kSync);
    ref_cfg.psdu = psdu;
    openuwb::hrp::tx::WaveformSynthesizer ref_builder(ref_cfg);
    BOOST_REQUIRE_MESSAGE(ref_builder.prepare(err), err);
    const openuwb::hrp::tx::FrameSynthSpec ref_spec = make_fixed_nominal_spec(
        ref_cfg.mod_cfg, psdu, openuwb::hrp::tx::PulseShape::Legacy);
    openuwb::hrp::tx::SplitWaveform ref_split;
    BOOST_REQUIRE_MESSAGE(
        ref_builder.synthesize_split(ref_spec, ref_split, nullptr, &err), err);
    BOOST_REQUIRE(ref_split.prefix_ref);
    const size_t prefix_len = ref_split.prefix_ref->prefix_samples;
    BOOST_REQUIRE_GT(prefix_len, 0u);

    bool starts_at_boundary = false;
    bool ends_at_boundary = false;
    for (const auto& f : bursts[0].fragments) {
        if (f.offset == prefix_len)
            starts_at_boundary = true;
        if (f.offset + f.count == prefix_len)
            ends_at_boundary = true;
    }
    BOOST_CHECK(starts_at_boundary);
    BOOST_CHECK(ends_at_boundary);
    BOOST_CHECK_LT(prefix_len, bursts[0].total_samples);

    // Identical frames produce identical sent sample streams.
    BOOST_REQUIRE_EQUAL(bursts[0].samples.size(), bursts[1].samples.size());
    BOOST_CHECK(std::memcmp(bursts[0].samples.data(), bursts[1].samples.data(),
                            bursts[0].samples.size() * sizeof(int16_t)) == 0);
}

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_scatter_gather_stress)
{
    constexpr size_t kFrames = 40;
    constexpr size_t kSync = 1024;
    const std::vector<size_t> codes = {9, 10, 11, 12};
    const std::vector<uint8_t> psdu = {0xA0, 0xA1, 0xA2, 0xA3,
                                       0xA4, 0xA5, 0xA6, 0xA7};

    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = false;
    cfg.burst.max_fragment_size = 65536;
    cfg.slot_depth = 4;
    cfg.synth_workers = 4;
    cfg.max_pulses = kFrames;
    cfg.frame_source = std::make_shared<CyclingCodeFrameSource>(
        codes, kSync, psdu, kFrames);

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    bcfg.device_time_start = 0;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);

    BOOST_CHECK_EQUAL(stats.pulses_attempted, kFrames);
    BOOST_CHECK_EQUAL(stats.pulses_sent, kFrames);
    BOOST_CHECK_EQUAL(stats.pulses_failed, 0u);
    BOOST_CHECK_EQUAL(stats.frames_generated, kFrames);
    BOOST_CHECK_EQUAL(stats.frames_fallback_legacy, 0u);
    BOOST_CHECK_GT(stats.prefix_snapshot_hits, 0u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, kFrames);

    const auto recs = backend.records();
    BOOST_REQUIRE_EQUAL(recs.size(), kFrames);
    for (const auto& r : recs) {
        BOOST_CHECK(!r.timed);
        BOOST_CHECK_GT(r.samples_sent, 0u);
        BOOST_REQUIRE_EQUAL(r.stitched_ch.size(), 1u);
        BOOST_REQUIRE(!r.flags.empty());
        BOOST_CHECK(r.flags.front() & radio::kFlagStartOfBurst);
        BOOST_CHECK(r.flags.back() & radio::kFlagEndOfBurst);
    }

    // seq 1 and seq 5 both carry code 10 with the same spec.
    auto ref_cfg = make_builder_cfg(kSync);
    ref_cfg.mod_cfg.code_index = 10;
    ref_cfg.psdu = psdu;
    openuwb::hrp::tx::WaveformSynthesizer ref_builder(ref_cfg);
    BOOST_REQUIRE_MESSAGE(ref_builder.prepare(err), err);
    const openuwb::hrp::tx::FrameSynthSpec ref_spec = make_fixed_nominal_spec(
        ref_cfg.mod_cfg, psdu, openuwb::hrp::tx::PulseShape::Legacy);

    std::vector<std::complex<int16_t>> ref_full;
    BOOST_REQUIRE_MESSAGE(
        ref_builder.synthesize(ref_spec, ref_full, nullptr, nullptr, &err), err);

    const auto& code10_a = recs[1].stitched_ch[0];
    const auto& code10_b = recs[5].stitched_ch[0];
    BOOST_REQUIRE_EQUAL(code10_a.size(), ref_full.size() * 2);
    BOOST_REQUIRE_EQUAL(code10_b.size(), ref_full.size() * 2);

    // Repeated same-code frames produce the exact same sent stream...
    BOOST_CHECK(std::memcmp(code10_a.data(), code10_b.data(),
                            code10_a.size() * sizeof(int16_t)) == 0);
    // ... and it matches the single-buffer reference waveform.
    BOOST_CHECK(std::memcmp(code10_a.data(), ref_full.data(),
                            code10_a.size() * sizeof(int16_t)) == 0);
    BOOST_CHECK_EQUAL(stats.burst_samples, ref_full.size());
}

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_error_returns_false_and_slot_depth_zero)
{
    // Regression #12: slot_depth == 0 defaults to 6.
    {
        auto cfg = make_base_cfg();
        cfg.burst.timed_mode = false;
        cfg.slot_depth = 0;
        cfg.synth_workers = 1;
        cfg.max_pulses = 2;
        cfg.frame_source = std::make_shared<CyclingCodeFrameSource>(
            std::vector<size_t>{10}, 16, std::vector<uint8_t>{1, 2, 3, 4}, 2);
        openuwb::radio::FakeTxBurstSink::Config bcfg;
        openuwb::radio::FakeTxBurstSink backend(bcfg);
        openuwb::runtime::tx::TxEngine pipe(cfg, backend);
        openuwb::runtime::tx::TxEngineStats stats;
        std::string err;
        BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
        BOOST_CHECK_EQUAL(stats.pulses_sent, 2u);
    }

    // Regression #1: real-time TxEngine::run() returns false on source error.
    struct FailingFrameSource : public openuwb::runtime::tx::ITxFrameSource {
        bool is_static() const override { return false; }
        size_t max_native_samples_hint() const override { return 1200000; }
        bool prepare(std::string&) override { return true; }
        openuwb::runtime::tx::TxFrameStatus next_frame(uint64_t, openuwb::runtime::tx::TxFrameScheduleSpec&,
                                     std::string& error) override
        {
            error = "injected source error";
            return openuwb::runtime::tx::TxFrameStatus::Error;
        }
    };

    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = false;
    cfg.slot_depth = 2;
    cfg.synth_workers = 1;
    cfg.max_pulses = 4;
    cfg.frame_source = std::make_shared<FailingFrameSource>();
    openuwb::radio::FakeTxBurstSink::Config bcfg;
    openuwb::radio::FakeTxBurstSink backend(bcfg);
    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_CHECK(!pipe.run(stats, err));
    BOOST_CHECK(!err.empty());
}

BOOST_AUTO_TEST_CASE(tx_pipeline_realtime_retune_recomputes_tx_ticks)
{
    // Regression #2a: when tune_channel advances device time, tx_ticks must be
    // recomputed after tuning so it stays in the future (no LateCommand).
    class RetuneAdvancingBackend : public openuwb::radio::ITxBurstSink {
    public:
        bool prepare(std::string&) override { return true; }
        radio::BurstStatus send_burst(const openuwb::radio::TxSendRequest& req,
                                     openuwb::radio::TxSendResult& out) override
        {
            out = openuwb::radio::TxSendResult{};
            const int64_t now = ticks_.load(std::memory_order_relaxed);
            if (req.timed && req.tx_ticks <= now) {
                out.status = radio::BurstStatus::LateCommand;
                return out.status;
            }
            sent_ticks_.push_back(req.tx_ticks);
            post_tune_ticks_.push_back(now);
            ticks_.fetch_add(100000, std::memory_order_relaxed);
            out.samples_sent = req.total_samples;
            out.status = radio::BurstStatus::Ok;
            return out.status;
        }
        bool wait_burst_ack(uint64_t, uint64_t, radio::BurstStatus& s,
                            std::string&) override
        {
            s = radio::BurstStatus::Ok;
            return true;
        }
        radio::BurstStatus tune_channel(size_t, double hz, double& actual,
                                       std::string&) override
        {
            actual = hz;
            // Simulate a 1-second retune latency at 737.28 MHz.
            ticks_.fetch_add(737280000, std::memory_order_relaxed);
            return radio::BurstStatus::Ok;
        }
        int64_t device_time_ticks() const override
        {
            return ticks_.load(std::memory_order_relaxed);
        }
        radio::TxAsyncCounts tx_async_counts() const override { return {}; }
        void request_stop() override { stop_.store(true); }
        bool stop_requested() const override { return stop_.load(); }

        std::vector<int64_t> sent_ticks_;
        std::vector<int64_t> post_tune_ticks_;

    private:
        std::atomic<int64_t> ticks_{ 0 };
        std::atomic<bool> stop_{ false };
    };

    class HoppingFreqSource : public openuwb::runtime::tx::ITxFrameSource {
    public:
        bool is_static() const override { return false; }
        size_t max_native_samples_hint() const override { return 1200000; }
        bool prepare(std::string&) override { return true; }
        openuwb::runtime::tx::TxFrameStatus next_frame(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                     std::string&) override
        {
            if (seq >= 2)
                return openuwb::runtime::tx::TxFrameStatus::EndOfStream;
            out.seq = seq;
            out.synth.mod_cfg.code_index = 10;
            out.synth.mod_cfg.sync_repetitions = 16;
            out.synth.mod_cfg.sfd_mode = "4z2";
            out.synth.mod_cfg.insert_sts = false;
            out.synth.mod_cfg.peak_amplitude = 0.8f;
            out.synth.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Legacy;
            out.synth.psdu = { 0x01, 0x02, 0x03, 0x04 };
            out.synth.append_fcs = true;
            out.synth.gain_mode = hrp::tx::GainMode::FixedNominal;
            out.synth.nominal_peak = 0.8f;
            out.synth.amplitude_scale = 1.0f;
            out.center_freq_hz_override = (seq == 1) ? 6520.0e6 : 6489.6e6;
            return openuwb::runtime::tx::TxFrameStatus::Ready;
        }
    };

    auto cfg = make_base_cfg();
    cfg.burst.timed_mode = true;
    cfg.estimate_device_time = false;
    cfg.slot_depth = 2;
    cfg.synth_workers = 1;
    cfg.max_pulses = 2;
    cfg.frame_source = std::make_shared<HoppingFreqSource>();

    RetuneAdvancingBackend backend;
    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
    BOOST_CHECK_EQUAL(stats.tunes, 1u);
    BOOST_CHECK_EQUAL(stats.late_commands, 0u);
    BOOST_CHECK_EQUAL(stats.pulses_sent, 2u);
    BOOST_REQUIRE_EQUAL(backend.sent_ticks_.size(), 2u);
    BOOST_CHECK_GT(backend.sent_ticks_[1], backend.post_tune_ticks_[1]);
}

BOOST_AUTO_TEST_SUITE_END()
