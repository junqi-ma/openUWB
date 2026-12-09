/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/radio/trx_echo_backend.h>
#include <openuwb/radio/fake_trx_echo_backend.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/sensing/bistatic_radar_engine.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/sensing/radar_control.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/runtime/rx/scheduled_rx_engine.h>

#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <vector>

using namespace openuwb;

namespace {

static void attach_tx_taps(openuwb::hrp::tx::SynthConfig& cfg)
{
    std::string err;
    const std::string path = openuwb::runtime::resolve_tx_resampler_taps(
        cfg.native_rate_hz);
    BOOST_REQUIRE_MESSAGE(!path.empty(), "missing TX resampler taps");
    BOOST_REQUIRE_MESSAGE(
        openuwb::runtime::load_binary_vector(path, cfg.resampler_taps, err),
        err);
}


class LoopbackEchoBackend : public radio::ITrxEchoBackend {
public:
    LoopbackEchoBackend(size_t delay_native, float phase_rad)
        : delay_native_(delay_native), phase_rad_(phase_rad)
    {
    }

    size_t last_rx_total() const { return rx_cmd_.total_samples; }

    bool prepare(std::string& error) override
    {
        error.clear();
        stop_ = false;
        now_ticks_ = 0;
        return true;
    }

    radio::BurstStatus issue_rx(const radio::RxCommand& cmd, std::string& error) override
    {
        error.clear();
        rx_cmd_ = cmd;
        rx_armed_ = true;
        return radio::BurstStatus::Ok;
    }

    radio::BurstStatus issue_tx(const radio::TxCommand& cmd, std::string& error) override
    {
        error.clear();
        if (!rx_armed_ || cmd.schedule_index != rx_cmd_.schedule_index)
            return radio::BurstStatus::BrokenChain;

        const int64_t tx_rel = cmd.tx_ticks - rx_cmd_.rx_ticks;
        if (tx_rel < 0)
            return radio::BurstStatus::BrokenChain;

        // Gather TX SC16 into linear buffer (channel 0 for multi-TX)
        std::vector<std::complex<int16_t>> tx_buf(cmd.total_samples);
        size_t tx_off = 0;
        if (cmd.tx_channel_count > 1 && cmd.tx_multi_fragments != nullptr) {
            for (size_t f = 0; f < cmd.fragment_count; ++f) {
                const auto& frag = cmd.tx_multi_fragments[f];
                std::memcpy(static_cast<void*>(tx_buf.data() + tx_off),
                            static_cast<const void*>(frag.tx_data[0]),
                            frag.count * sizeof(std::complex<int16_t>));
                tx_off += frag.count;
            }
        } else {
            for (size_t f = 0; f < cmd.fragment_count; ++f) {
                const auto& frag = cmd.fragments[f];
                std::memcpy(static_cast<void*>(tx_buf.data() + tx_off),
                            static_cast<const void*>(frag.tx_data),
                            frag.count * sizeof(std::complex<int16_t>));
                tx_off += frag.count;
            }
        }

        // Write delayed & phase-rotated echo into RX fragments
        std::vector<std::complex<int16_t>> rx_buf(
            rx_cmd_.total_samples, std::complex<int16_t>(0, 0));
        const float cs = std::cos(phase_rad_);
        const float sn = std::sin(phase_rad_);
        const size_t start = static_cast<size_t>(tx_rel) + delay_native_;
        for (size_t i = 0; i < tx_buf.size() && start + i < rx_buf.size(); ++i) {
            const float re = static_cast<float>(tx_buf[i].real());
            const float im = static_cast<float>(tx_buf[i].imag());
            const float r2 = re * cs - im * sn;
            const float i2 = re * sn + im * cs;
            rx_buf[start + i] = std::complex<int16_t>(
                static_cast<int16_t>(std::llround(r2)),
                static_cast<int16_t>(std::llround(i2)));
        }

        size_t rx_off = 0;
        for (size_t f = 0; f < rx_cmd_.fragment_count; ++f) {
            const auto& frag = rx_cmd_.fragments[f];
            std::memcpy(frag.rx_data, rx_buf.data() + rx_off,
                        frag.count * sizeof(std::complex<int16_t>));
            rx_off += frag.count;
        }

        last_tx_ticks_ = cmd.tx_ticks;
        last_tx_total_ = cmd.total_samples;
        return radio::BurstStatus::Ok;
    }

    bool collect_result(uint64_t schedule_index,
                        uint64_t /*wait_ms*/,
                        radio::BurstResult& out) override
    {
        out = radio::BurstResult{};
        out.schedule_index = schedule_index;
        out.status = radio::BurstStatus::Ok;
        out.tx_ticks = last_tx_ticks_;
        out.rx_ticks = rx_cmd_.rx_ticks;
        out.rx_time_ticks = rx_cmd_.rx_ticks;
        out.tx_samples_requested = last_tx_total_;
        out.tx_samples_sent = last_tx_total_;
        out.rx_samples_requested = rx_cmd_.total_samples;
        out.rx_samples_received = rx_cmd_.total_samples;
        rx_armed_ = false;
        now_ticks_ += 3686400;
        return true;
    }

    void abort_rx() override { rx_armed_ = false; }
    void request_stop() override { stop_ = true; }
    bool stop_requested() const override { return stop_; }
    int64_t device_time_ticks() const override { return now_ticks_; }
    radio::BurstStatus tune(double, std::string&) override { return radio::BurstStatus::Ok; }

private:
    size_t delay_native_ = 0;
    float phase_rad_ = 0.0f;
    bool stop_ = false;
    bool rx_armed_ = false;
    int64_t now_ticks_ = 0;
    int64_t last_tx_ticks_ = 0;
    uint64_t last_tx_total_ = 0;
    radio::RxCommand rx_cmd_;
};

class CaptureCirSink : public runtime::rx::ICirSink {
public:
    struct Captured {
        size_t tap_count = 0;
        size_t peak_tap = 0;
        float peak_abs = 0.0f;
        float peak_phase = 0.0f;
        int64_t cir_axis_origin = -1;
        int64_t detected_sync_origin = -1;
        cir::CirStatus status = cir::CirStatus::InvalidInput;
    };

    bool emit(const cir::CirRecord& rec) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        Captured c;
        c.status = rec.status;
        c.tap_count = rec.tap_count;
        c.peak_tap = rec.peak_tap;
        c.peak_abs = rec.peak_abs;
        c.cir_axis_origin = rec.cir_axis_origin;
        c.detected_sync_origin = rec.detected_sync_origin;
        if (rec.raw_taps && rec.peak_tap < rec.tap_count) {
            c.peak_phase = std::arg(rec.raw_taps[rec.peak_tap]);
        }
        items_.push_back(c);
        return true;
    }

    std::vector<Captured> items() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        return items_;
    }

private:
    mutable std::mutex mu_;
    std::vector<Captured> items_;
};

size_t run_loopback_case(double native_rate_hz,
                         size_t delay_native,
                         float phase_rad,
                         float& out_phase)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = native_rate_hz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = native_rate_hz;
    ecfg.scheduler.pri_num = std::llround(0.005 * native_rate_hz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * native_rate_hz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.radar_cfg.use_predicted_timing = true;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(delay_native, phase_rad);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);
    std::vector<std::vector<uint8_t>> decoded_psdus;
    pipe.set_output_callback([&](const runtime::sensing::RadarBurstOutput& out) {
        if (out.demod_fcs_pass)
            decoded_psdus.push_back(out.demod_psdu);
    });
    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.echo_ok, 2u);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 2u);
    BOOST_REQUIRE_EQUAL(decoded_psdus.size(), 2u);
    BOOST_REQUIRE_GE(decoded_psdus[0].size(), 4u);
    BOOST_CHECK_EQUAL(decoded_psdus[0][0], 0x11);
    BOOST_CHECK_EQUAL(decoded_psdus[0][1], 0x22);
    BOOST_CHECK_EQUAL(decoded_psdus[0][2], 0x33);
    BOOST_CHECK_EQUAL(decoded_psdus[0][3], 0x44);

    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    BOOST_CHECK(items[0].status == cir::CirStatus::Ok);
    out_phase = items[0].peak_phase;
    return items[0].peak_tap;
}

} // namespace

BOOST_AUTO_TEST_SUITE(monostatic_echo_pipeline)

BOOST_AUTO_TEST_CASE(monostatic_echo_737_and_491_delay_and_phase_recovery)
{
    float ph0 = 0.0f, ph1 = 0.0f;
    const size_t tap0 = run_loopback_case(support::kNativeRate737p28MHz, 0, 0.0f, ph0);
    const size_t tap1 = run_loopback_case(support::kNativeRate737p28MHz, 12, 0.75f, ph1);
    const int expected_shift = static_cast<int>(std::llround(12.0 * 65.0 / 48.0));
    BOOST_CHECK_LE(std::abs(static_cast<int>(tap1 - tap0) - expected_shift), 1);
    BOOST_CHECK_SMALL(ph1 - ph0 - 0.75f, 0.15f);

    // CG400 491.52 MS/s (65/32)
    float ph_cg0 = 0.0f, ph_cg1 = 0.0f;
    const size_t cg_tap0 = run_loopback_case(support::kNativeRate491p52MHz, 0, 0.0f, ph_cg0);
    const size_t cg_tap1 = run_loopback_case(support::kNativeRate491p52MHz, 8, -0.60f, ph_cg1);
    const int cg_shift = static_cast<int>(std::llround(8.0 * 65.0 / 32.0));
    BOOST_CHECK_LE(std::abs(static_cast<int>(cg_tap1 - cg_tap0) - cg_shift), 1);
    BOOST_CHECK_SMALL(ph_cg1 - ph_cg0 + 0.60f, 0.15f);
}

BOOST_AUTO_TEST_CASE(monostatic_rx_window_aligns_to_samples_per_cycle)
{
    // UHD X410 streams in 8-sample groups; an unaligned NUM_SAMPS_AND_DONE
    // request is rounded up by the server, and the unconsumed tail shifts the
    // predicted CIR origin by (aligned - requested) samples on every burst.
    BOOST_CHECK_EQUAL(runtime::sensing::kUhdRxSamplesPerCycle, 8u);
    BOOST_CHECK_EQUAL(runtime::sensing::align_rx_window_samples(93619u), 93624u);
    BOOST_CHECK_EQUAL(runtime::sensing::align_rx_window_samples(93644u), 93648u);
    BOOST_CHECK_EQUAL(runtime::sensing::align_rx_window_samples(93648u), 93648u);

    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * ecfg.native_rate_hz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * ecfg.native_rate_hz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.radar_cfg.use_predicted_timing = true;
    // Deliberately not a multiple of the radio group size.
    const size_t requested =
        tx_wave.size() + static_cast<size_t>(ecfg.scheduler.pre_guard_ticks) +
        4093;
    BOOST_REQUIRE_NE(requested % runtime::sensing::kUhdRxSamplesPerCycle, 0u);
    ecfg.rx_window_samples = requested;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(0, 0.0f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);
    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);

    BOOST_CHECK_EQUAL(stats.echo_ok, 2u);
    BOOST_CHECK_EQUAL(backend.last_rx_total(),
                      runtime::sensing::align_rx_window_samples(requested));
    BOOST_CHECK_EQUAL(backend.last_rx_total() %
                          runtime::sensing::kUhdRxSamplesPerCycle,
                      0u);
}

BOOST_AUTO_TEST_CASE(monostatic_multiworker_ordered_commit)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0xAA, 0xBB, 0xCC, 0xDD};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.dsp_workers = 4;
    ecfg.max_pulses = 16;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(6, 0.25f);
    std::vector<uint64_t> seqs;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, nullptr);
    pipe.set_output_callback([&](const runtime::sensing::RadarBurstOutput& out) {
        seqs.push_back(out.cir_rec.seq_id);
    });
    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 16u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 16u);
    BOOST_REQUIRE_EQUAL(seqs.size(), 16u);
    for (uint64_t i = 0; i < 16; ++i) {
        BOOST_CHECK_EQUAL(seqs[i], i);
    }
}

BOOST_AUTO_TEST_CASE(monostatic_fail_open_and_require_sfd_gate)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};
    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 3;
    ecfg.arm_delay_s = 0.001;

    // 1. Default fail-open: FakeTrxEchoBackend returns non-UWB data; demod fails
    //    but fixed TX zero-point CIR still succeeds.
    {
        radio::FakeTrxEchoBackend::Config fcfg;
        fcfg.device_time_auto_advance = ecfg.scheduler.pri_num;
        radio::FakeTrxEchoBackend backend(fcfg);
        ecfg.require_sfd = false;
        runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, nullptr);
        runtime::sensing::MonostaticRadarStats stats;
        BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
        BOOST_CHECK_EQUAL(stats.cir_ok, 3u);
        BOOST_CHECK_EQUAL(stats.cir_fail, 0u);
        BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 0u);
    }

    // 2. Gate enabled: require_sfd=true rejects non-UWB bursts.
    {
        radio::FakeTrxEchoBackend::Config fcfg;
        fcfg.device_time_auto_advance = ecfg.scheduler.pri_num;
        radio::FakeTrxEchoBackend backend(fcfg);
        ecfg.require_sfd = true;
        runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, nullptr);
        runtime::sensing::MonostaticRadarStats stats;
        BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
        BOOST_CHECK_EQUAL(stats.cir_ok, 0u);
        BOOST_CHECK_EQUAL(stats.cir_fail, 3u);
    }
}

BOOST_AUTO_TEST_CASE(monostatic_decode_payload_off)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};
    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.decode_payload = false;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(10, 0.4f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);
    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 0u);
    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    BOOST_CHECK(items[0].status == cir::CirStatus::Ok);
}

BOOST_AUTO_TEST_CASE(bistatic_standard_demod_and_cir_sink)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0xDE, 0xAD, 0xBE, 0xEF};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    const size_t period_native = std::llround(0.002 * support::kNativeRate737p28MHz);
    const size_t pre_guard = 1474; // ~2 us
    const size_t capture = tx_wave.size() + 2048;
    const size_t post_guard = 1024;
    std::vector<std::complex<int16_t>> stream(
        2 * period_native, std::complex<int16_t>(0, 0));
    for (size_t w = 0; w < 2; ++w) {
        const size_t off = w * period_native + pre_guard;
        std::copy(tx_wave.begin(), tx_wave.end(),
                  stream.begin() + static_cast<std::ptrdiff_t>(off));
    }

    const std::string tmp_path = "/tmp/qa_bistatic_demod_cir_test.sc16";
    {
        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
        BOOST_REQUIRE(ofs.good());
        ofs.write(reinterpret_cast<const char*>(stream.data()),
                  static_cast<std::streamsize>(stream.size() * sizeof(std::complex<int16_t>)));
        BOOST_REQUIRE(ofs.good());
    }

    class CaptureFullSink : public runtime::rx::ICirSink {
    public:
        std::vector<cir::CirRecord> recs;
        std::vector<std::vector<std::complex<float>>> raws;
        bool emit(const cir::CirRecord& rec) override
        {
            recs.push_back(rec);
            if (rec.raw_taps && rec.tap_count > 0) {
                raws.emplace_back(rec.raw_taps, rec.raw_taps + rec.tap_count);
            } else {
                raws.emplace_back();
            }
            return true;
        }
    } sink;

    runtime::rx::ScheduledRxConfig pcfg;
    pcfg.source_type = runtime::rx::StreamSourceType::Replay;
    pcfg.replay_file = tmp_path;
    pcfg.native_rate = support::kNativeRate737p28MHz;
    pcfg.work_rate = openuwb::hrp::kHrpWorkSampleRateHz;
    pcfg.period_s = 0.002;
    pcfg.pre_guard_samples = pre_guard;
    pcfg.capture_samples = capture;
    pcfg.post_guard_samples = post_guard;
    pcfg.consumer_mode = runtime::rx::ConsumerMode::CommDemod;
    pcfg.dsp_workers = 2;
    pcfg.max_windows = 2;
    pcfg.radar_cfg.code_index = 9;
    pcfg.radar_cfg.sync_repetitions = 64;
    pcfg.radar_cfg.sfd_mode = "4z2";
    pcfg.radar_cfg.cir_pre = 16;
    pcfg.radar_cfg.cir_post = 100;
    pcfg.radar_cfg.cir_skip_initial = 10;
    pcfg.radar_cfg.cir_repetitions = 54;
    pcfg.demod_profile = openuwb::hrp::rx::DemodConfig::Default();
    pcfg.demod_profile.frame.code_index = 9;
    pcfg.demod_profile.frame.sync_repetitions = 64;
    pcfg.demod_profile.frame.sfd_mode = "4z2";
    pcfg.demod_profile.cir.pre_samples = 8;
    pcfg.demod_profile.cir.post_samples = 30;
    pcfg.demod_profile.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Acquire;
    pcfg.demod_profile.timing.sparse = true;
    pcfg.demod_profile.decode.cmf_path = openuwb::hrp::rx::CmfPathMode::FusedPhrAndPayload;
    pcfg.cir_sink = &sink;
    pcfg.cir_source_mode = cir::CirSourceMode::BistaticSensing;

    runtime::rx::ScheduledRxEngine pipe(pcfg);
    BOOST_REQUIRE(pipe.initialize());
    pipe.start();
    pipe.wait();

    std::string lerr;
    const auto mono_ledger = pipe.ledger();
    BOOST_CHECK_MESSAGE(mono_ledger.verify_invariants(&lerr), lerr);
    BOOST_CHECK_EQUAL(mono_ledger.completed_windows, 2u);

    const auto& results = pipe.results();
    BOOST_REQUIRE_EQUAL(results.size(), 2u);
    for (size_t i = 0; i < 2; ++i) {
        BOOST_CHECK(results[i].demod_executed);
        BOOST_CHECK(results[i].demod_fcs_pass);
        BOOST_REQUIRE_GE(results[i].demod_psdu.size(), 4u);
        BOOST_CHECK_EQUAL(results[i].demod_psdu[0], 0xDE);
        BOOST_CHECK_EQUAL(results[i].demod_psdu[1], 0xAD);
        BOOST_CHECK_EQUAL(results[i].demod_psdu[2], 0xBE);
        BOOST_CHECK_EQUAL(results[i].demod_psdu[3], 0xEF);
    }

    BOOST_REQUIRE_EQUAL(sink.recs.size(), 2u);
    for (size_t i = 0; i < 2; ++i) {
        BOOST_CHECK_EQUAL(sink.recs[i].seq_id, i);
        BOOST_CHECK(sink.recs[i].status == cir::CirStatus::Ok);
        BOOST_CHECK(sink.recs[i].source_mode == cir::CirSourceMode::BistaticSensing);
        BOOST_CHECK_EQUAL(sink.recs[i].tap_count, 116u);
        BOOST_CHECK_GT(sink.recs[i].peak_abs, 0.0f);
    }

    std::remove(tmp_path.c_str());
}

BOOST_AUTO_TEST_CASE(monostatic_jam_nonzero_delay_keeps_cir_zero_point)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    float ph_base = 0.0f;
    const size_t base_peak_tap = run_loopback_case(support::kNativeRate737p28MHz, 8, 0.0f, ph_base);

    runtime::sensing::JamPlanConfig jcfg;
    jcfg.enable = true;
    jcfg.native_rate_hz = support::kNativeRate737p28MHz;
    jcfg.delay_mode = radio::JamDelayMode::Fixed;
    jcfg.delay_us = -2.0;
    jcfg.delay_random_us = 0.0;

    runtime::sensing::JamPlanController jam_ctrl(jcfg, tx_wave, tx_wave);
    BOOST_REQUIRE_MESSAGE(jam_ctrl.prepare(err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.rx_window_samples = static_cast<size_t>(ecfg.scheduler.pre_guard_ticks) +
                             static_cast<size_t>(jam_ctrl.phys_tx_len_native()) + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(8, 0.0f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);
    pipe.set_boundary_hook([&](uint64_t schedule_index,
                               radio::ITrxEchoBackend& bkend,
                               runtime::sensing::RadarBurstMeta& meta,
                               radio::TxCommand& tx_cmd,
                               std::string& hook_err) -> bool {
        return jam_ctrl.on_burst_boundary(
            schedule_index, bkend, meta, tx_cmd, hook_err);
    });

    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 2u);
    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    BOOST_CHECK_LE(
        std::abs(static_cast<int>(items[0].peak_tap) - static_cast<int>(base_peak_tap)),
        1);
}

BOOST_AUTO_TEST_CASE(monostatic_sic_code11_config_runs_cleanly)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;
    ecfg.sic_enable = true;
    ecfg.sic_code_index = 11;
    ecfg.sic_sync_reps = 64;
    ecfg.sic_sfd_mode = "4z2";

    LoopbackEchoBackend backend(10, 0.2f);
    bool saw_sic = false;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, nullptr);
    pipe.set_output_callback([&](const runtime::sensing::RadarBurstOutput& out) {
        if (out.sic_executed)
            saw_sic = true;
    });
    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK(saw_sic);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 2u);
}

BOOST_AUTO_TEST_CASE(bistatic_rx_pipeline_blind_acquire_lock_cfo_and_cir_sink)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0xDE, 0xAD, 0xBE, 0xEF};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    const size_t period_native = std::llround(0.002 * support::kNativeRate737p28MHz);
    const size_t t0_blind = 123456;
    const size_t n_bursts = 6;
    const size_t total_samples = t0_blind + n_bursts * period_native + 32768;
    const double cfo_hz = 4000.0;
    const double two_pi_df = 2.0 * M_PI * cfo_hz / support::kNativeRate737p28MHz;

    std::vector<std::complex<int16_t>> stream(
        total_samples, std::complex<int16_t>(0, 0));
    for (size_t w = 0; w < n_bursts; ++w) {
        const size_t off = t0_blind + w * period_native;
        for (size_t i = 0; i < tx_wave.size(); ++i) {
            const double ang = two_pi_df * static_cast<double>(off + i);
            const double cs = std::cos(ang);
            const double sn = std::sin(ang);
            const double re = static_cast<double>(tx_wave[i].real());
            const double im = static_cast<double>(tx_wave[i].imag());
            stream[off + i] = std::complex<int16_t>(
                static_cast<int16_t>(std::llround(re * cs - im * sn)),
                static_cast<int16_t>(std::llround(re * sn + im * cs)));
        }
    }

    const std::string tmp_path = "/tmp/qa_bistatic_blind_rx_test.sc16";
    {
        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
        BOOST_REQUIRE(ofs.good());
        ofs.write(reinterpret_cast<const char*>(stream.data()),
                  static_cast<std::streamsize>(stream.size() * sizeof(std::complex<int16_t>)));
        BOOST_REQUIRE(ofs.good());
    }

    class CaptureFullSink : public runtime::rx::ICirSink {
    public:
        std::vector<cir::CirRecord> recs;
        bool emit(const cir::CirRecord& rec) override
        {
            recs.push_back(rec);
            return true;
        }
    } sink;

    runtime::sensing::BistaticRadarConfig bcfg;
    bcfg.replay_file = tmp_path;
    bcfg.paced_replay = false;
    bcfg.native_rate_hz = support::kNativeRate737p28MHz;
    bcfg.nominal_period_s = 0.002;
    bcfg.decode_payload = true;
    bcfg.lock_require_fcs = true;
    bcfg.lock_verify_observations = 2;
    bcfg.dsp_workers = 2;
    bcfg.radar_cfg.code_index = 9;
    bcfg.radar_cfg.sync_repetitions = 64;
    bcfg.radar_cfg.sfd_mode = "4z2";
    bcfg.radar_cfg.cir_pre = 16;
    bcfg.radar_cfg.cir_post = 100;
    bcfg.radar_cfg.cir_skip_initial = 10;
    bcfg.radar_cfg.cir_repetitions = 54;

    std::vector<runtime::sensing::RadarBurstOutput> outputs;
    runtime::sensing::BistaticRadarEngine pipe(bcfg, &sink);
    pipe.set_output_callback([&](const runtime::sensing::RadarBurstOutput& out) {
        outputs.push_back(out);
    });

    runtime::sensing::BistaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
    BOOST_CHECK_GE(stats.acq_seeds, 1u);
    BOOST_CHECK_GE(stats.lock_entries, 1u);
    BOOST_CHECK(stats.final_lock_state == openuwb::hrp::rx::LockState::Locked);
    BOOST_CHECK_EQUAL(stats.windows_completed, 6u);
    BOOST_CHECK_EQUAL(stats.cir_ok, 6u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 6u);

    BOOST_REQUIRE_EQUAL(sink.recs.size(), 6u);
    BOOST_REQUIRE_EQUAL(outputs.size(), 6u);
    for (size_t i = 0; i < 6; ++i) {
        BOOST_CHECK_EQUAL(sink.recs[i].seq_id, i);
        BOOST_CHECK(sink.recs[i].status == cir::CirStatus::Ok);
        BOOST_CHECK(sink.recs[i].source_mode == cir::CirSourceMode::BistaticSensing);
        BOOST_CHECK_EQUAL(sink.recs[i].tap_count, 116u);
        BOOST_CHECK_LT(std::abs(sink.recs[i].cfo_hz - cfo_hz), 300.0);
        BOOST_REQUIRE_GE(outputs[i].demod_psdu.size(), 4u);
        BOOST_CHECK_EQUAL(outputs[i].demod_psdu[0], 0xDE);
        BOOST_CHECK_EQUAL(outputs[i].demod_psdu[1], 0xAD);
        BOOST_CHECK_EQUAL(outputs[i].demod_psdu[2], 0xBE);
        BOOST_CHECK_EQUAL(outputs[i].demod_psdu[3], 0xEF);
    }

    std::remove(tmp_path.c_str());
}

BOOST_AUTO_TEST_CASE(monostatic_large_cir_post_clamps_locked_roi)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 450;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(8, 0.0f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);

    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 2u);
    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    for (const auto& item : items) {
        BOOST_CHECK_EQUAL(item.tap_count, 466u);
        BOOST_CHECK_GT(item.peak_tap, 10u);
        BOOST_CHECK_LT(item.peak_tap, 70u);
    }
}

BOOST_AUTO_TEST_CASE(bistatic_rx_pipeline_preamble_only_no_payload_short_window)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0xDE, 0xAD, 0xBE, 0xEF};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    const size_t period_native = std::llround(0.002 * support::kNativeRate737p28MHz);
    const size_t t0_blind = 123456;
    const size_t n_bursts = 6;
    const size_t total_samples = t0_blind + n_bursts * period_native + 32768;
    const double cfo_hz = 4000.0;
    const double two_pi_df = 2.0 * M_PI * cfo_hz / support::kNativeRate737p28MHz;

    std::vector<std::complex<int16_t>> stream(
        total_samples, std::complex<int16_t>(0, 0));
    for (size_t w = 0; w < n_bursts; ++w) {
        const size_t off = t0_blind + w * period_native;
        for (size_t i = 0; i < tx_wave.size(); ++i) {
            const double ang = two_pi_df * static_cast<double>(off + i);
            const double cs = std::cos(ang);
            const double sn = std::sin(ang);
            const double re = static_cast<double>(tx_wave[i].real());
            const double im = static_cast<double>(tx_wave[i].imag());
            stream[off + i] = std::complex<int16_t>(
                static_cast<int16_t>(std::llround(re * cs - im * sn)),
                static_cast<int16_t>(std::llround(re * sn + im * cs)));
        }
    }

    const std::string tmp_path = "/tmp/qa_bistatic_preamble_only_test.sc16";
    {
        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
        BOOST_REQUIRE(ofs.good());
        ofs.write(reinterpret_cast<const char*>(stream.data()),
                  static_cast<std::streamsize>(stream.size() * sizeof(std::complex<int16_t>)));
        BOOST_REQUIRE(ofs.good());
    }

    class CaptureFullSink : public runtime::rx::ICirSink {
    public:
        std::vector<cir::CirRecord> recs;
        bool emit(const cir::CirRecord& rec) override
        {
            recs.push_back(rec);
            return true;
        }
    } sink;

    runtime::sensing::BistaticRadarConfig bcfg;
    bcfg.replay_file = tmp_path;
    bcfg.paced_replay = false;
    bcfg.native_rate_hz = support::kNativeRate737p28MHz;
    bcfg.nominal_period_s = 0.002;
    bcfg.decode_payload = false;
    bcfg.lock_require_fcs = false;
    bcfg.lock_verify_observations = 2;
    bcfg.max_psdu_bytes = 0;
    bcfg.dsp_workers = 2;
    bcfg.radar_cfg.code_index = 9;
    bcfg.radar_cfg.sync_repetitions = 64;
    bcfg.radar_cfg.sfd_mode = "4z2";
    bcfg.radar_cfg.cir_pre = 16;
    bcfg.radar_cfg.cir_post = 100;
    bcfg.radar_cfg.cir_skip_initial = 10;
    bcfg.radar_cfg.cir_repetitions = 54;

    runtime::sensing::BistaticRadarEngine pipe(bcfg, &sink);
    runtime::sensing::BistaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
    BOOST_CHECK_GE(stats.acq_seeds, 1u);
    BOOST_CHECK_GE(stats.lock_entries, 1u);
    BOOST_CHECK(stats.final_lock_state == openuwb::hrp::rx::LockState::Locked);
    BOOST_CHECK_EQUAL(stats.windows_completed, 6u);
    BOOST_CHECK_EQUAL(stats.cir_ok, 6u);
    BOOST_CHECK_EQUAL(stats.demod_ok, 6u);

    BOOST_REQUIRE_EQUAL(sink.recs.size(), 6u);
    for (size_t i = 0; i < 6; ++i) {
        BOOST_CHECK_EQUAL(sink.recs[i].seq_id, i);
        BOOST_CHECK(sink.recs[i].status == cir::CirStatus::Ok);
        BOOST_CHECK(sink.recs[i].source_mode == cir::CirSourceMode::BistaticSensing);
        BOOST_CHECK_EQUAL(sink.recs[i].tap_count, 116u);
        BOOST_CHECK_EQUAL(sink.recs[i].cir_axis_origin, sink.recs[i].detected_sync_origin);
        BOOST_CHECK_GT(sink.recs[i].peak_abs, 0.0f);
        BOOST_CHECK_LT(std::abs(sink.recs[i].cfo_hz - cfo_hz), 300.0);
    }

    std::remove(tmp_path.c_str());
}

BOOST_AUTO_TEST_CASE(monostatic_first_path_origin_reuses_demod_cir)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 256;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.cir_origin = runtime::sensing::MonostaticCirOrigin::FirstPath;
    ecfg.decode_payload = false;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(8, 0.0f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);

    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    for (const auto& item : items) {
        BOOST_CHECK_EQUAL(item.tap_count, 272u);
        BOOST_CHECK_EQUAL(item.cir_axis_origin, item.detected_sync_origin);
        BOOST_CHECK_GE(item.peak_tap, 12u);
        BOOST_CHECK_LE(item.peak_tap, 20u);
        BOOST_CHECK_GT(item.peak_abs, 0.0f);
    }
}

BOOST_AUTO_TEST_CASE(monostatic_first_path_origin_with_payload_decode)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    wcfg.psdu = {0x11, 0x22, 0x33, 0x44};

    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> tx_wave;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(tx_wave, nullptr, &err), err);

    runtime::sensing::MonostaticRadarConfig ecfg;
    ecfg.native_rate_hz = support::kNativeRate737p28MHz;
    ecfg.scheduler.pri_num = std::llround(0.005 * support::kNativeRate737p28MHz);
    ecfg.scheduler.pri_den = 1;
    ecfg.scheduler.pre_guard_ticks = std::llround(2e-6 * support::kNativeRate737p28MHz);
    ecfg.radar_cfg.code_index = 9;
    ecfg.radar_cfg.sync_repetitions = 64;
    ecfg.radar_cfg.sfd_mode = "4z2";
    ecfg.radar_cfg.cir_pre = 16;
    ecfg.radar_cfg.cir_post = 100;
    ecfg.radar_cfg.cir_skip_initial = 10;
    ecfg.radar_cfg.cir_repetitions = 54;
    ecfg.cir_origin = runtime::sensing::MonostaticCirOrigin::FirstPath;
    ecfg.decode_payload = true;
    ecfg.rx_window_samples = tx_wave.size() + ecfg.scheduler.pre_guard_ticks + 4096;
    ecfg.max_pulses = 2;
    ecfg.arm_delay_s = 0.001;

    LoopbackEchoBackend backend(8, 0.0f);
    CaptureCirSink sink;
    runtime::sensing::MonostaticRadarEngine pipe(ecfg, backend, &sink);

    runtime::sensing::MonostaticRadarStats stats;
    BOOST_REQUIRE_MESSAGE(pipe.run(tx_wave, stats, err), err);
    BOOST_CHECK_EQUAL(stats.cir_ok, 2u);
    BOOST_CHECK_EQUAL(stats.demod_fcs_ok, 2u);
    const auto items = sink.items();
    BOOST_REQUIRE_EQUAL(items.size(), 2u);
    for (const auto& item : items) {
        BOOST_CHECK_EQUAL(item.tap_count, 116u);
        BOOST_CHECK_EQUAL(item.cir_axis_origin, item.detected_sync_origin);
    }
}

BOOST_AUTO_TEST_SUITE_END()
