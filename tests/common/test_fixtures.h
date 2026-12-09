// Copyright (c) 2026 OpenUWB Contributors
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Shared, process-wide read-only QA fixtures for the aggregated
// Boost.Test binaries (Test Architecture v2, Phase T1).
//
// Test TUs that used to load the same golden files from disk once per test
// case (and once per scratch DemodScratch) now share one cached copy.  The
// caches are function-local statics: thread-safe first use, immutable after
// it, and empty when the file cannot be read (callers BOOST_REQUIRE on the
// expected size, exactly as the loaders they replace did).
#ifndef OPENUWB_TEST_COMMON_TEST_FIXTURES_H
#define OPENUWB_TEST_COMMON_TEST_FIXTURES_H

#include <complex>
#include <cstdint>
#include <random>
#include <vector>

namespace openuwb::test_common {

// testdata/reference_preamble.bin (1016 complex<float> SYNC samples).
const std::vector<std::complex<float>>& reference_preamble();

// testdata/reference_preamble_code10_998p4.cf32 (1016 samples).
const std::vector<std::complex<float>>& reference_preamble_code10_998p4();

// testdata/realtime_demod_golden/window.cfile.
const std::vector<std::complex<float>>& golden_window();

// Fill `out` (resized to `n` when needed) with unit-variance complex AWGN
// drawn from `rng`/`gauss`, real part first -- byte-identical draw order to
// the per-case loops this replaces, so seeded streams are unchanged.
void fill_awgn(std::vector<std::complex<float>>& out, std::mt19937& rng,
               std::normal_distribution<float>& gauss);

// Convenience overload: deterministic stream seeded by `seed`.
void fill_awgn(std::vector<std::complex<float>>& out, uint32_t seed);

} // namespace openuwb::test_common

#endif // OPENUWB_TEST_COMMON_TEST_FIXTURES_H
