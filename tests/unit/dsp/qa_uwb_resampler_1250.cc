// SPDX-License-Identifier: GPL-3.0-or-later
#include <boost/test/unit_test.hpp>
#include <openuwb/dsp/resampler_1250_998p4.h>
#include <openuwb/support/sample_rate.h>

#include <algorithm>
#include <complex>
#include <cstring>
#include <fstream>
#include <numeric>
#include <random>

namespace {
using cf = std::complex<float>;
using cd = std::complex<double>;
using sc16 = std::complex<int16_t>;

std::vector<float> asset(const char* name, size_t length, double gain)
{
    std::ifstream file(std::string(UWB_SOURCE_DATA_DIR) + "/resampler_1250_998p4/" + name,
                       std::ios::binary);
    std::vector<float> taps(length);
    BOOST_REQUIRE(file.read(reinterpret_cast<char*>(taps.data()), length * sizeof(float)));
    BOOST_CHECK(file.peek() == EOF);
    BOOST_CHECK(std::equal(taps.begin(), taps.end(), taps.rbegin()));
    BOOST_CHECK_SMALL(std::accumulate(taps.begin(), taps.end(), 0.0) / gain - 1, 1e-6);
    return taps;
}

template<class Sample>
std::vector<cd> reference(const std::vector<Sample>& x, const std::vector<float>& taps,
                          size_t l, size_t m)
{
    if (x.empty())
        return {};
    std::vector<cd> y(((x.size() - 1) * l + taps.size() - 1) / m + 1);
    for (size_t i = 0; i < y.size(); ++i) {
        const auto index = i * m / l;
        const auto phase = i * m % l;
        for (size_t j = phase, k = 0; j < taps.size() && k <= index; j += l, ++k) {
            if (index - k < x.size())
                y[i] += cd(x[index - k]) * double(taps[j]);
        }
    }
    return y;
}

template<class T>
void compare(const std::vector<cf>& actual, const std::vector<T>& expected)
{
    BOOST_REQUIRE_EQUAL(actual.size(), expected.size());
    double max_error = 0;
    for (size_t i = 0; i < actual.size(); ++i)
        max_error = std::max(max_error, std::abs(cd(actual[i]) - cd(expected[i])));
    BOOST_CHECK_LT(max_error, 1e-5);
}

std::vector<sc16> input(size_t n)
{
    std::mt19937 rng(1250);
    std::uniform_int_distribution<int> amplitude(-32768, 32767);
    std::vector<sc16> samples(n);
    for (auto& sample : samples)
        sample = sc16(amplitude(rng), amplitude(rng));
    return samples;
}

template<uint32_t L>
void test_stage(const std::vector<float>& taps)
{
    using Core = openuwb::dsp::NearUnityResampler<L>;
    Core core(taps);
    Core scalar(taps);
    scalar.force_scalar_kernel();
    typename Core::Scratch scratch;
    core.prepare_scratch(scratch);
    for (const size_t n : {0, 1, 7, 8991}) {
        const auto iq = input(n);
        // Exact-sized inputs expose terminal vector overreads to ASan.
        constexpr float scale = 0.000027f;
        std::vector<cf> x(n);
        std::transform(iq.begin(), iq.end(), x.begin(), [](sc16 sample) {
            return cf(sample.real() * scale, sample.imag() * scale);
        });
        const auto expected = reference(x, taps, L, L + 1);
        BOOST_REQUIRE_EQUAL(expected.size(), core.output_length(n));
        std::vector<cf> y(expected.size()), sc16_y(y.size()), scalar_y(y.size());
        core.process_range(x.data(), n, y.data(), 0, y.size());
        core.process_range_sc16(iq.data(), n, scale, sc16_y.data(), 0, y.size(), scratch);
        scalar.process_range(x.data(), n, scalar_y.data(), 0, y.size());
        compare(y, expected);
        compare(y, scalar_y);
        if (y.empty())
            continue;
        BOOST_CHECK_EQUAL(std::memcmp(y.data(), sc16_y.data(), y.size() * sizeof(cf)), 0);
        // Single-output requests use the dot product even inside SIMD groups.
        for (size_t i = 0; i < y.size(); ++i)
            core.process_range(x.data(), n, sc16_y.data() + i, i, i + 1);
        BOOST_CHECK_EQUAL(std::memcmp(y.data(), sc16_y.data(), y.size() * sizeof(cf)), 0);
        for (size_t lo : {size_t(0), size_t(L - 1), size_t(L), size_t(4095), y.size() - 1}) {
            if (lo < y.size()) {
                const auto hi = std::min(lo + 199, y.size());
                core.process_range_sc16(iq.data(), n, scale, sc16_y.data(), lo, hi, scratch);
                BOOST_CHECK_EQUAL(std::memcmp(y.data() + lo, sc16_y.data(), (hi - lo) * sizeof(cf)), 0);
            }
        }
    }
}
} // namespace

BOOST_AUTO_TEST_SUITE(resampler_1250)

BOOST_AUTO_TEST_CASE(stages_match_upfirdn)
{
    test_stage<4>(asset("stage1_4_5_eq16.f32", 71, 4));
    test_stage<4>(asset("stage1_4_5_wide.f32", 35, 4));
    test_stage<624>(asset("stage2_624_625.f32", 5615, 624));
    // Generic dispatch and all possible SIMD tails.
    for (size_t history : {1, 2, 3, 4, 7})
        test_stage<4>(std::vector<float>(4 * history - 1, 1.f / history));
}

BOOST_AUTO_TEST_CASE(cascade_ranges_and_coordinates)
{
    using namespace openuwb;
    const auto first = asset("stage1_4_5_eq16.f32", 71, 4);
    const auto second = asset("stage2_624_625.f32", 5615, 624);
    auto iq = input(11113);
    dsp::Resampler1250To998p4 rs(first, second, iq.size());
    std::vector<cf> x;
    for (auto sample : iq)
        x.emplace_back(sample.real() / 32768.f, sample.imag() / 32768.f);
    const auto expected = reference(reference(x, first, 4, 5), second, 624, 625);
    std::vector<cf> y;
    BOOST_REQUIRE_EQUAL(rs.process_window_sc16(iq.data(), iq.size(), 1.f / 32768, y), expected.size());
    compare(y, expected);
    std::vector<cf> split(y.size());
    // Different interval and block origins must give identical output.
    for (size_t lo = 0; lo < y.size(); lo += 4223) {
        const auto hi = std::min(y.size(), lo + 4223);
        BOOST_CHECK_EQUAL(rs.process_range_sc16(iq.data(), iq.size(), 1.f / 32768,
                                               split.data(), split.size(), lo, hi), hi - lo);
    }
    BOOST_CHECK_EQUAL(std::memcmp(y.data(), split.data(), split.size() * sizeof(cf)), 0);

    std::fill(iq.begin(), iq.end(), sc16{});
    const size_t impulse = 8093;
    iq[impulse] = sc16(16000, 0);
    rs.process_window_sc16(iq.data(), iq.size(), 1.f / 32768, y);
    const auto peak = std::max_element(y.begin(), y.end(),
        [](auto a, auto b) { return std::norm(a) < std::norm(b); });
    BOOST_CHECK_LE(std::abs(std::distance(y.begin(), peak) - rs.work_from_native(impulse)), 1.0);
    BOOST_CHECK_SMALL(rs.native_from_work(rs.work_from_native(impulse)) - impulse, 1e-9);
    BOOST_CHECK(support::classify_native_rate(1250e6) == support::NativeRateProfile::Rate1250M);
    BOOST_CHECK(!support::is_supported_uhd_native_rate(1250e6));
}

BOOST_AUTO_TEST_SUITE_END()
