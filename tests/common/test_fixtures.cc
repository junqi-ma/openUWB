// Copyright (c) 2026 OpenUWB Contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "test_fixtures.h"

#include <fstream>
#include <string>

namespace openuwb::test_common {
namespace {

std::vector<std::complex<float>> load_cf32_file(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f)
        return {};
    f.seekg(0, std::ios::end);
    const size_t bytes = static_cast<size_t>(f.tellg());
    f.seekg(0, std::ios::beg);
    if (bytes == 0 || bytes % sizeof(std::complex<float>) != 0)
        return {};
    std::vector<std::complex<float>> out(bytes / sizeof(std::complex<float>));
    f.read(reinterpret_cast<char*>(out.data()),
           static_cast<std::streamsize>(bytes));
    if (!f)
        return {};
    return out;
}

std::string testdata(const char* rel)
{
#ifdef UWB_TESTDATA_DIR
    return std::string(UWB_TESTDATA_DIR) + "/" + rel;
#else
    return std::string("../../../testdata") + "/" + rel;
#endif
}

} // namespace

const std::vector<std::complex<float>>& reference_preamble()
{
    static const std::vector<std::complex<float>> cache =
        load_cf32_file(testdata("reference_preamble.bin"));
    return cache;
}

const std::vector<std::complex<float>>& reference_preamble_code10_998p4()
{
    static const std::vector<std::complex<float>> cache =
        load_cf32_file(testdata("reference_preamble_code10_998p4.cf32"));
    return cache;
}

const std::vector<std::complex<float>>& golden_window()
{
    static const std::vector<std::complex<float>> cache =
        load_cf32_file(testdata("realtime_demod_golden/window.cfile"));
    return cache;
}

void fill_awgn(std::vector<std::complex<float>>& out, std::mt19937& rng,
               std::normal_distribution<float>& gauss)
{
    for (auto& v : out) {
        const float re = gauss(rng);
        const float im = gauss(rng);
        v = std::complex<float>(re, im);
    }
}

void fill_awgn(std::vector<std::complex<float>>& out, uint32_t seed)
{
    std::mt19937 rng(seed);
    std::normal_distribution<float> gauss(0.0f, 1.0f);
    fill_awgn(out, rng, gauss);
}

} // namespace openuwb::test_common
