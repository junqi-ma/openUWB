// SPDX-License-Identifier: GPL-3.0-or-later
#include <boost/test/unit_test.hpp>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <string_view>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <numeric>
#include <random>

namespace {
using namespace openuwb;
using namespace openuwb::runtime::rx;
using cf = std::complex<float>;
using cd = std::complex<double>;
using sc16 = std::complex<int16_t>;
constexpr size_t kPad = 2048;
constexpr float kIqRms = 542.f / 32768;
constexpr double kPi = 3.14159265358979323846;

std::vector<float> load_taps(const std::string& profile)
{
    const auto path = runtime::try_resolve_rx_resampler_taps(737.28e6, profile);
    BOOST_REQUIRE(path);
    const auto taps = runtime::try_load_binary_vector<float>(path.value());
    BOOST_REQUIRE(taps);
    return taps.value();
}

std::array<std::vector<float>, 2> load_1250(const std::string& profile)
{
    const auto paths = runtime::try_resolve_rx_resampler_1250_taps(profile);
    BOOST_REQUIRE(paths);
    const auto first = runtime::try_load_binary_vector<float>(paths.value().stage1);
    const auto second = runtime::try_load_binary_vector<float>(paths.value().stage2);
    BOOST_REQUIRE(first);
    BOOST_REQUIRE(second);
    return {first.value(), second.value()};
}

struct Packet {
    std::vector<uint8_t> wire;
    std::vector<cf> work, sync;
    hrp::rx::DemodConfig config;

    explicit Packet(size_t bytes)
        : wire(hrp::tx::make_random_psdu(bytes - 2, 1250, true)),
          config(hrp::rx::DemodConfig::Default())
    {
        hrp::tx::ModConfig mod;
        mod.code_index = 10;
        mod.sync_repetitions = 256;
        mod.sfd_mode = "4z2";
        mod.peak_amplitude = .8f;
        const size_t length = hrp::tx::packet_samples_998p4(
            mod.sync_repetitions, hrp::GetSfdSequence(mod.sfd_mode).size(),
            wire.size(), false, &mod.pulse);
        hrp::tx::ModScratch scratch;
        scratch.reserve(127, length);
        work.resize(kPad + length + kPad);
        size_t written = 0;
        BOOST_REQUIRE(hrp::tx::modulate_waveform(
            wire.data(), wire.size(), mod, scratch, work.data() + kPad, length, written));
        BOOST_REQUIRE_EQUAL(written, length);
        const auto reference = runtime::try_load_binary_vector<cf>(
            std::string(UWB_SOURCE_DATA_DIR) + "/reference_preamble_code10_998p4.cf32");
        BOOST_REQUIRE(reference);
        sync = reference.value();
        config.frame.code_index = mod.code_index;
        config.frame.sync_repetitions = mod.sync_repetitions;
        config.frame.sfd_mode = mod.sfd_mode;
        config.cir.repetitions = mod.sync_repetitions - config.cir.skip_initial_repetitions;
        config.timing.search_margin = 131072;
        config.timing.max_backtrack_symbols = 128;
    }
};

// Independent noncausal windowed-sinc reference. Design all fractional
// phases in double and use a common 340 MHz cutoff for both native grids.
std::vector<cf> reference_native(const Packet& packet, size_t l, size_t m)
{
    constexpr int radius = 40;
    constexpr double cutoff = 340.0 / 998.4;
    std::vector<std::array<double, 2 * radius>> phases(l);
    for (size_t p = 0; p < l; ++p) {
        auto& taps = phases[p];
        for (int k = 1 - radius; k <= radius; ++k) {
            const double t = k - double(p) / l;
            const double sinc = t == 0 ? 2 * cutoff : std::sin(2 * kPi * cutoff * t) / (kPi * t);
            const double w = kPi * t / radius;
            taps[k + radius - 1] = sinc * (0.42 + 0.5 * std::cos(w) + 0.08 * std::cos(2 * w));
        }
        const double gain = std::accumulate(taps.begin(), taps.end(), 0.0);
        for (auto& tap : taps)
            tap /= gain;
    }
    std::vector<cf> native((packet.work.size() * l + m - 1) / m);
    const auto length = static_cast<int64_t>(packet.work.size());
    for (size_t j = 0; j < native.size(); ++j) {
        const auto center = static_cast<int64_t>(j * m / l);
        const auto& taps = phases[j * m % l];
        cd sample{};
        for (int k = 1 - radius; k <= radius; ++k) {
            const auto index = center + k;
            if (index >= 0 && index < length)
                sample += cd(packet.work[index]) * taps[k + radius - 1];
        }
        native[j] = cf(sample);
    }
    const auto begin = native.begin() + kPad * l / m;
    const auto end = native.end() - kPad * l / m;
    const double energy = std::accumulate(begin, end, 0.0,
        [](double sum, cf sample) { return sum + std::norm(sample); });
    const float scale = kIqRms / std::sqrt(energy / std::distance(begin, end));
    for (auto& sample : native)
        sample *= scale;
    return native;
}

std::vector<sc16> quantize(const std::vector<cf>& native, double fs,
                           uint32_t seed = 1250, double snr = std::numeric_limits<double>::infinity(),
                           double interferer_mhz = 0, double isr = 0)
{
    std::mt19937 rng(seed);
    // Same 500 MHz in-band SNR convention as proto_low_snr_signal.py.
    const float sigma = kIqRms * std::sqrt(std::pow(10., -snr / 10.) * fs / 500. / 2.);
    std::normal_distribution<float> normal(0.f, 1.f);
    const double tone_amplitude = interferer_mhz ? kIqRms * std::pow(10., isr / 20.) : 0;
    const auto tone_step = std::polar(1., 2 * kPi * interferer_mhz / fs);
    cd tone(tone_amplitude, 0);
    auto sample16 = [](float v) {
        return static_cast<int16_t>(std::clamp(std::lround(v * 32768), -32768L, 32767L));
    };
    std::vector<sc16> iq(native.size());
    for (size_t i = 0; i < iq.size(); ++i) {
        cf sample = native[i] + cf(tone);
        if (sigma > 0)
            sample += sigma * cf(normal(rng), normal(rng));
        iq[i] = {sample16(sample.real()), sample16(sample.imag())};
        tone *= tone_step;
    }
    return iq;
}

PacketProcessingResult decode(RxBurstProcessor& processor, const Packet& packet,
                              const std::vector<sc16>& iq, double native_rate,
                              bool eager = false)
{
    PacketRequest request;
    request.predicted_rel_work = std::llround(
        processor.work_from_native(kPad * native_rate / 998.4));
    return processor.process(request, iq.data(), iq.size(), packet.config, false, eager);
}

bool valid(const PacketProcessingResult& result, const Packet& packet)
{
    return result.decoded.payload.fcs_pass && result.decoded.payload.bytes == packet.wire;
}

template<class T>
void write(const std::filesystem::path& path, const std::vector<T>& data)
{
    std::ofstream file(path, std::ios::binary);
    BOOST_REQUIRE(file.write(reinterpret_cast<const char*>(data.data()), data.size() * sizeof(T)));
}
} // namespace

BOOST_AUTO_TEST_SUITE(rx_1250)

BOOST_AUTO_TEST_CASE(decodes_clean_frames)
{
    const auto taps = load_1250("eq16");
    const auto legacy_taps = load_taps("eq16");
    for (size_t bytes : {16, 127}) {
        const Packet packet(bytes);
        const auto iq = quantize(reference_native(packet, 3125, 2496), 1250);
        const auto legacy_iq = quantize(reference_native(packet, 48, 65), 737.28);
        RxBurstProcessor receiver(taps[0], taps[1], packet.sync, iq.size());
        RxBurstProcessor legacy(legacy_taps, packet.sync, legacy_iq.size());
        const auto a = decode(receiver, packet, iq, 1250).decoded;
        const auto b = decode(legacy, packet, legacy_iq, 737.28).decoded;
        BOOST_REQUIRE(a.payload.fcs_pass);
        BOOST_REQUIRE(b.payload.fcs_pass);
        BOOST_CHECK(a.payload.bytes == packet.wire);
        BOOST_CHECK(b.payload.bytes == packet.wire);
        const double delay_delta = receiver.work_from_native(0) - legacy.work_from_native(0);
        BOOST_CHECK_LE(std::abs(a.sfd.sfd_start_sample - b.sfd.sfd_start_sample - delay_delta), 1.);
        const auto cir_a = a.cir.cir_axis_origin + static_cast<int64_t>(a.cir.peak_tap);
        const auto cir_b = b.cir.cir_axis_origin + static_cast<int64_t>(b.cir.peak_tap);
        BOOST_CHECK_LE(std::abs(cir_a - cir_b - delay_delta), 1.);
        const auto eager = decode(receiver, packet, iq, 1250, true);
        BOOST_REQUIRE(valid(eager, packet));
        BOOST_CHECK_EQUAL(eager.decoded.sfd.sfd_start_sample, a.sfd.sfd_start_sample);
        if (bytes == 127) {
            if (const char* path = std::getenv("UWB_1250_FIXTURE_DIR")) {
                const std::filesystem::path directory(path);
                write(directory / "packet.sc16", iq);
                write(directory / "sync.cf32", packet.sync);
                write(directory / "reference_work.cf32", packet.work);
                write(directory / "reference_737.sc16", legacy_iq);
                write(directory / "wire.bin", packet.wire);
                std::ofstream starts(directory / "starts.txt");
                starts << std::llround(kPad * 1250. / 998.4) << '\n';
                BOOST_TEST_MESSAGE("Offline fixture length: " << iq.size());
            }
        }
    }
    BOOST_CHECK(!runtime::try_resolve_rx_resampler_1250_taps("typo"));
    BOOST_CHECK(!runtime::try_resolve_rx_resampler_taps(1250e6));
    BOOST_CHECK(!runtime::try_resolve_tx_resampler_taps(1250e6));
}

BOOST_AUTO_TEST_CASE(low_snr_and_interference)
{
    const Packet packet(127);
    const auto data = reference_native(packet, 3125, 2496);
    const auto legacy_data = reference_native(packet, 48, 65);
    const auto eq = load_1250("eq16");
    const auto wide = load_1250("wide");
    RxBurstProcessor eq_rx(eq[0], eq[1], packet.sync, data.size());
    RxBurstProcessor wide_rx(wide[0], wide[1], packet.sync, data.size());
    RxBurstProcessor legacy(load_taps("eq16"), packet.sync, legacy_data.size());
    for (const double snr : {-14., -17., -20.}) {
        size_t failures_eq = 0, failures_wide = 0, failures_legacy = 0;
        for (uint32_t seed = 1250; seed < 1310; ++seed) {
            const auto iq = quantize(data, 1250, seed, snr);
            failures_eq += !valid(decode(eq_rx, packet, iq, 1250), packet);
            failures_wide += !valid(decode(wide_rx, packet, iq, 1250), packet);
            const auto baseline = quantize(legacy_data, 737.28, seed, snr);
            failures_legacy += !valid(decode(legacy, packet, baseline, 737.28), packet);
        }
        BOOST_TEST_MESSAGE("SNR " << snr << " dB FER counts (737.28/eq16/wide): "
                           << failures_legacy << '/' << failures_eq << '/' << failures_wide << " of 60");
        BOOST_CHECK_LE(failures_eq, failures_legacy + 2);
    }
    for (const double isr : {0., 10., 20.}) {
        size_t passed_eq = 0, passed_wide = 0;
        for (double f : {-490., -460., -430., 430., 460., 490.}) {
            const auto iq = quantize(data, 1250, 1250, std::numeric_limits<double>::infinity(), f, isr);
            passed_eq += valid(decode(eq_rx, packet, iq, 1250), packet);
            passed_wide += valid(decode(wide_rx, packet, iq, 1250), packet);
        }
        BOOST_CHECK_EQUAL(passed_eq, 6);
        BOOST_CHECK_EQUAL(passed_wide, 6);
        BOOST_TEST_MESSAGE("ISR " << isr << " dB FCS passes (eq16/wide): "
                           << passed_eq << '/' << passed_wide << " of 6");
    }
}

// Invoked explicitly by tools/performance/run_rx_1250_benchmark.py.
BOOST_AUTO_TEST_CASE(serial_abba)
{
    using Clock = std::chrono::steady_clock;
    const Packet packet(127);
    auto first = quantize(reference_native(packet, 3125, 2496), 1250);
    auto baseline = quantize(reference_native(packet, 48, 65), 737.28);
    first.resize(780000);
    baseline.resize(460000);
    const auto eq = load_1250("eq16");
    const auto wide = load_1250("wide");
    RxBurstProcessor eq_rx(eq[0], eq[1], packet.sync, first.size());
    RxBurstProcessor wide_rx(wide[0], wide[1], packet.sync, first.size());
    RxBurstProcessor legacy(load_taps("eq16"), packet.sync, baseline.size());
    RxBurstProcessor ch250(load_taps("ch250_eq16"), packet.sync, baseline.size());

    struct Profile {
        std::string_view name;
        RxBurstProcessor& receiver;
        const std::vector<sc16>& iq;
        double rate;
    };
    const Profile a{"737.28/eq16", legacy, baseline, 737.28};
    for (const Profile b : {Profile{"1250/eq16", eq_rx, first, 1250},
                            Profile{"1250/wide", wide_rx, first, 1250},
                            Profile{"737.28/ch250_eq16", ch250, baseline, 737.28}}) {
        for (bool eager : {false, true}) {
            for (const auto* profile : {&a, &b})
                BOOST_REQUIRE(valid(decode(profile->receiver, packet, profile->iq, profile->rate, eager),
                                    packet));
            for (size_t round = 0; round < 12; ++round) {
                for (const auto* profile : {&a, &b, &b, &a}) {
                    const auto start = Clock::now();
                    const auto result = decode(profile->receiver, packet, profile->iq,
                                               profile->rate, eager);
                    const auto end = Clock::now();
                    BOOST_REQUIRE(valid(result, packet));
                    const double elapsed = std::chrono::duration<double, std::micro>(end - start).count();
                    const double resample = std::chrono::duration<double, std::micro>(
                        result.resample_end - start).count();
                    std::cout << "BENCH " << b.name << ' ' << profile->name << ' '
                              << eager << ' ' << elapsed << ' ' << resample << ' '
                              << result.resampled_samples << '\n';
                }
            }
        }
    }
    // Standalone stages use full buffers and a different working set from the cascade.
    dsp::NearUnityResampler<4> stage1_eq(eq[0]), stage1_wide(wide[0]);
    dsp::NearUnityResampler<4>::Scratch eq_scratch, wide_scratch;
    stage1_eq.prepare_scratch(eq_scratch);
    stage1_wide.prepare_scratch(wide_scratch);
    dsp::NearUnityResampler<624> stage2(eq[1]);
    std::vector<cf> intermediate(stage1_eq.output_length(first.size()));
    std::vector<cf> wide_intermediate(stage1_wide.output_length(first.size()));
    std::vector<cf> output(stage2.output_length(intermediate.size()));
    auto run_stage1 = [&](const auto& core, auto& destination, auto& scratch) {
        core.process_range_sc16(first.data(), first.size(), 1.f / 32768, destination.data(),
                                0, destination.size(), scratch);
    };
    auto run_stage2 = [&] {
        stage2.process_range(intermediate.data(), intermediate.size(), output.data(), 0, output.size());
    };
    for (int i = 0; i < 16; ++i) {
        auto measure = [](std::string_view name, const auto& operation) {
            const auto start = Clock::now();
            operation();
            const auto end = Clock::now();
            std::cout << "COMPONENT " << name << ' '
                      << std::chrono::duration<double, std::micro>(end - start).count() << '\n';
        };
        measure("stage1_eq16", [&] { run_stage1(stage1_eq, intermediate, eq_scratch); });
        measure("stage2", run_stage2);
        measure("stage1_wide", [&] { run_stage1(stage1_wide, wide_intermediate, wide_scratch); });
    }
    BOOST_CHECK(std::isfinite(output[kPad].real()));

}

BOOST_AUTO_TEST_SUITE_END()
