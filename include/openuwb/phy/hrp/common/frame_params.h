/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * IEEE 802.15.4a/z HRP air-interface parameters shared by TX and RX.
 *
 * This header is pure protocol vocabulary: no I/O, no hardware, no threads.
 * It will grow the full HrpFrameParams definition in the baseband phase; the
 * code-index / repetition / PSDU validation helpers already live here because
 * both phy_hrp and sic need them.
 */

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace openuwb {
namespace hrp {

/// HRP baseband work rate (62.4 MHz mean PRF x 16).
inline constexpr double kHrpWorkSampleRateHz = 998400000.0;
inline constexpr double kHrpMeanPrfMHz = 62.4;
inline constexpr size_t kHrpSamplesPerSymbol = 1016;
inline constexpr size_t kHrpSamplesPerChip = 2;
inline constexpr size_t kHrpChipsPerSymbol = 508;
inline constexpr size_t kHrpSpreadingFactor = 4;
inline constexpr size_t kHrpIpatovLength = 127;
inline constexpr size_t kHrpSyncSymbols = 64;
inline constexpr size_t kHrpSfdSymbols = 8;


/// Air-interface frame parameters shared by TX modulation and RX capture.
enum class SfdMode : uint8_t {
    Standard8 = 0,
    NonStandard8 = 1,
    Hrp4z_8 = 2,
    Hrp4z_4 = 3,
    Hrp4z_16 = 4,
};

struct HrpFrameParams {
    size_t code_index = 9;        // 9..12
    size_t sync_repetitions = 64; // 16..4096 (padded/cropped profiles: 1..2048)
    std::string sfd_mode = "4z2";
    double data_rate_mbps = 6.81;
    size_t max_psdu_bytes = 127;
    bool insert_sts = false;
};

/// Largest PSDU the HRP PHR can describe.
inline constexpr size_t kMaxPsduBytes = 127;

/// Preamble repetition counts a padded/cropped BPRF profile may use.
inline constexpr size_t kHrpSyncRepetitions[] = {
    1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048
};

inline bool sync_reps_supported(size_t n)
{
    for (size_t v : kHrpSyncRepetitions) {
        if (n == v)
            return true;
    }
    return false;
}

inline const char* sync_reps_supported_list()
{
    return "1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024 or 2048";
}

inline bool is_valid_hrp_code_index(size_t n)
{
    return n >= 9 && n <= 12;
}

inline const std::array<int8_t, 8> kSfdDecawave = { -1, -1, -1, -1, 1, -1, 0, 0 };
inline const std::array<int8_t, 8> kSfdIeee = { 0, 1, 0, -1, 1, 0, 0, -1 };
inline const std::array<int8_t, 4> kSfd4z1 = { -1, -1, 1, -1 };
inline const std::array<int8_t, 8> kSfd4z2 = { -1, -1, -1, 1, -1, -1, 1, -1 };
inline const std::array<int8_t, 16> kSfd4z3 = { -1, -1, -1, -1, -1, 1, 1, -1,
                                                -1, 1, -1, 1, -1, -1, 1, -1 };
inline const std::array<int8_t, 32> kSfd4z4 = { -1, -1, -1, -1, -1, -1, -1, 1,
                                                -1, -1, 1, -1, -1, 1, -1, 1,
                                                -1, 1, -1, -1, -1, 1, 1, -1,
                                                -1, -1, 1, -1, 1, 1, -1, -1 };

struct SfdSequenceView {
    const int8_t* data = nullptr;
    size_t size = 0;
};

inline SfdSequenceView GetSfdSequenceView(const char* sfd_mode)
{
    if (!sfd_mode)
        return {};
    const std::string_view mode(sfd_mode);
    if (mode == "decawave")
        return { kSfdDecawave.data(), kSfdDecawave.size() };
    if (mode == "ieee")
        return { kSfdIeee.data(), kSfdIeee.size() };
    if (mode == "4z1")
        return { kSfd4z1.data(), kSfd4z1.size() };
    if (mode == "4z2")
        return { kSfd4z2.data(), kSfd4z2.size() };
    if (mode == "4z3")
        return { kSfd4z3.data(), kSfd4z3.size() };
    if (mode == "4z4")
        return { kSfd4z4.data(), kSfd4z4.size() };
    return {};
}

inline std::vector<int8_t> GetSfdSequence(const char* sfd_mode)
{
    const auto sequence = GetSfdSequenceView(sfd_mode);
    if (sequence.size == 0)
        return {};
    return {sequence.data, sequence.data + sequence.size};
}

// ---------------------------------------------------------------------------
// IEEE 802.15.4a HRP code-9 spreading sequence (Ipatov 127, from MATLAB
// lrwpan.internal.HRPCodes(9)).  Ternary {-1,0,+1}.  The de-spread chip
// stream is built by spreading this code by kHrpSpreadingFactor=4 then
// kHrpSamplesPerChip=2, giving kHrpChipsPerSymbol=508 sampled chips and
// kHrpSamplesPerSymbol=1016 waveform samples.
// ---------------------------------------------------------------------------
inline constexpr std::array<int8_t, kHrpIpatovLength> kPreambleCode9 = { {
    1, 0, 0, 1, 0, 0, 0, -1, 0, -1, -1, 0, 0, -1, -1, 1, 0, 1, 0, 1, 0, 0,
    -1, 1, -1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, -1, 0, 0, 0, 1, 0, 0, -1, 0,
    0, -1, -1, 0, -1, 1, 0, 1, 0, -1, -1, 0, -1, 1, 1, 1, 0, 1, 1, 0, 0, 0,
    1, -1, 0, 1, 0, 0, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 0, -1, 1, 0, 0, 1,
    0, 1, 0, -1, 0, 1, 1, -1, 1, -1, -1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
    0, 0, -1, 1, 0, 0, 0, 0, -1, 0, -1, 0, 0, 0, -1, -1, 1
} };

// ---------------------------------------------------------------------------
// IEEE 802.15.4a-2007 HRP code index 10 (Ipatov length 127, ternary {-1,0,+1}).
// Source: IEEE 802.15 contrib 15-05-0737-01-004a (length-127 preamble set for
// 500 MHz bands; sequence S10), cyclic origin phase-aligned to MATLAB
// lrwpan.internal.HRPCodes(10) / testdata/uwb_code10_preamble16_payload8.cfile.
//
// History: an earlier draft used the same published-table shift that makes
// code-9 match HRPCodes(9), but code-10 required an additional +23 cyclic
// roll to match HRPCodes(10) and the MATLAB-generated code-10 waveform
// (sparse-grid correlation ≈0.999 at sample phase 2; uncorrected origin
// collapsed CIR/soft-chip NS-SFD to noise on real DW1000 captures).
// Non-zero count = 64, energy = 64 — same as code-9.
// ---------------------------------------------------------------------------
inline constexpr std::array<int8_t, kHrpIpatovLength> kPreambleCode10 = { {
    1, 1, 0, 0, 1, 0, -1, 1, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, -1, 0,
    0, 0, -1, 0, 0, -1, -1, 0, 0, 0, -1, 0, 1, -1, 1, 0, -1, 0, 1, -1, 0, -1,
    1, 0, 0, 0, 0, 0, 1, -1, 0, 0, 1, 1, 0, -1, 0, 1, 0, 0, -1, -1, 1, 0,
    0, 1, 1, -1, 1, 0, 1, -1, 0, 1, 0, 0, 0, 0, -1, 0, -1, 0, -1, 0, -1, 1,
    1, -1, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 0, -1, 1, 0, 1, 1, 1, 0, 0, 0,
    -1, -1, -1, -1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 0, -1, -1
} };

// MATLAB R2025b lrwpan.internal.HRPCodes(11), exported on 2026-08-12.
inline constexpr std::array<int8_t, kHrpIpatovLength> kPreambleCode11 = { {
    -1, 1, -1, 0, 0, 0, 0, 1, 0, 0, -1, -1, 0, 0, 0, 0,
    0, -1, 0, 1, 0, 1, 0, 1, -1, 0, 1, 0, 0, 1, 0, 0,
    1, 0, -1, 0, 0, -1, 1, 1, 1, 0, 0, 1, 0, 0, 0, -1,
    1, 0, 1, 0, -1, 0, 0, 0, 0, 1, 1, 1, 1, 1, -1, 1,
    0, 1, -1, -1, 0, 1, -1, 0, 1, 1, -1, -1, 0, -1, 0, 0,
    0, 1, 0, -1, 1, 0, 0, 1, 0, 1, -1, -1, -1, -1, 0, 0,
    0, -1, 0, 0, 0, 0, 0, 0, -1, 1, 0, 0, 1, -1, 0, 1,
    1, 0, 0, 0, 1, 1, -1, 0, 0, 1, 1, -1, 0, -1, 0
} };

// MATLAB R2025b lrwpan.internal.HRPCodes(12), exported on 2026-08-12.
inline constexpr std::array<int8_t, kHrpIpatovLength> kPreambleCode12 = { {
    -1, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, -1, 0, 1, 0, -1,
    1, 0, -1, -1, -1, 1, -1, 1, 1, 0, 0, -1, 1, 0, 1, 1,
    0, 1, 0, 1, 0, 1, 0, 0, 0, -1, 0, 0, -1, 0, 0, -1,
    1, 0, 0, 1, -1, 1, 1, 0, 0, 0, -1, 1, -1, 0, -1, 1,
    1, 0, -1, 0, 1, 1, 1, 1, 0, -1, 0, 0, -1, 0, 1, 1,
    0, 0, 1, 0, 1, 0, 0, 1, 1, -1, 0, 0, 1, 0, 0, 0,
    1, -1, 0, 0, 0, -1, 0, -1, -1, 1, 0, 0, 0, 0, -1, 0,
    0, 0, 0, -1, -1, 0, 1, 0, 0, 0, 0, 0, 1, -1, -1
} };

// Returns the ternary Ipatov code for the given HRP code index.
// Supported: 9 (QM35825), 10–12 (common DW1000 HRP codes). Unknown indices
// fall back to code-9 with a stable pointer (public construction validates).
inline const int8_t* GetPreambleCode(size_t code_index)
{
    switch (code_index) {
    case 10: return kPreambleCode10.data();
    case 11: return kPreambleCode11.data();
    case 12: return kPreambleCode12.data();
    default: return kPreambleCode9.data();
    }
}

// ---------------------------------------------------------------------------
// Build the sampled chip stream for a preamble code: spread by
// kHrpSpreadingFactor, then upsample by kHrpSamplesPerChip.  Returns
// kHrpChipsPerSymbol (508) entries, matching MATLAB buildUwbReference's
// `sampled_code`.  Used by CIR estimation / de-spreading.
// ---------------------------------------------------------------------------
inline std::vector<int8_t> BuildSampledCode(const int8_t* code, size_t code_len)
{
    std::vector<int8_t> sampled(kHrpChipsPerSymbol, 0);
    // spread code: non-zero every kHrpSpreadingFactor-th chip
    // sampled: place each spread chip at kHrpSamplesPerChip grid
    for (size_t c = 0; c < code_len; ++c) {
        const size_t spread_pos = c * kHrpSpreadingFactor; // 0..507
        if (spread_pos < kHrpChipsPerSymbol)
            sampled[spread_pos] = code[c];
    }
    return sampled;
}


} // namespace hrp
} // namespace openuwb
