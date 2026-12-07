/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * HRP transmit pulse shaping, frame geometry and FCS helpers.
 *
 * IEEE 802.15.4a HRP BPRF modulator work grid (998.4 MS/s).  The pulse
 * specification selects the shaping kernel that the sparse TX synthesizer
 * applies to each unit impulse:
 *
 *   Legacy     the frozen 48-tap kPulse48 table (MATLAB golden profile)
 *   Gaussian   analytic Gaussian, sigma in ns
 *   Blackman   analytic band-limited Blackman-windowed sinc
 *   External   precomputed taps owned by the caller (ModConfig::external_taps)
 *
 * All lengths and offsets in this header are 998.4 MS/s work-grid samples.
 */

#pragma once

#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/phy/hrp/common/frame_params.h>

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace openuwb {
namespace hrp { namespace tx {

inline constexpr size_t kPulseTaps = 48;
inline constexpr size_t kPhrSymbols = 21;
inline constexpr size_t kPhrChipsPerBurst = 64;
inline constexpr size_t kPhrChipsPerSymbol = 512;
inline constexpr size_t kPayloadChipsPerBurst = 8;
inline constexpr size_t kPayloadChipsPerSymbol = 64;
inline constexpr size_t kPayloadScramblerOffset = 1344; // 21 * 64
inline constexpr float kDefaultPeakAmplitude = 0.8f;
inline constexpr size_t kMaxHrpTxSamples = 4194304; // 1<<22, 2048-SYNC+STS+127B
inline constexpr size_t kStsGapChips = 512;
inline constexpr size_t kStsActiveChipsBprf = 64 * 512; // 1 segment
inline constexpr size_t kStsChipsBprf =
    kStsGapChips + kStsActiveChipsBprf + kStsGapChips; // 33792
inline constexpr size_t kStsSamplesBprf =
    kStsChipsBprf * openuwb::hrp::kHrpSamplesPerChip; // 67584
inline constexpr size_t kStsSpreadingBprf = 8;
inline constexpr size_t kStsDrbgBits = 128;
inline constexpr size_t kStsDrbgBlocksBprf =
    kStsActiveChipsBprf / (kStsDrbgBits * kStsSpreadingBprf); // 32

// Multi-slot modulator caches.  The BPRF preamble codes 9..12 map directly to
// the four PN slots, so a code-hopping burst never re-generates or evicts a
// spreading sequence.  The prefix event cache is an LRU of the full
// SYNC+SFD+STS event lists; the TX synthesizer consumes them by reference.
inline constexpr size_t kPnCacheSlots = 4;
inline constexpr size_t kPrefixCacheSlots = 8;

inline constexpr size_t kGaussianPulseTaps = 49;
inline constexpr size_t kGaussianPulseCenter = 12;
inline constexpr size_t kBlackmanPulseTaps = 129;
inline constexpr size_t kBlackmanPulseCenter = 64;
inline constexpr size_t kMaxExternalPulseTaps = 4096;

// MATLAB allDRBG_STS.mat rows 0..31 (BPRF one segment).  Key/nonce are
// the toolbox defaults used by lrwpanWaveformGenerator.  The table lives
// in lib/phy/hrp/tx/modulator.cc.

enum class PulseShape : int {
    Legacy = 0,
    Gaussian = 1,
    Blackman = 2,
    External = 3, // precomputed taps (see design_tx_pulse.py)
};

struct PulseSpec {
    PulseShape shape = PulseShape::Legacy;
    float gaussian_sigma_ns = 2.5f;  // -67 dB tails at 10..100 ns
    float blackman_bw_mhz = 200.0f;  // target one-sided spectral edge
    size_t external_n_taps = 0;      // valid when shape == External
    size_t external_center = 0;      // peak tap, metadata only
};

/// Generate the shaping taps for a validated PulseSpec.  Returns an empty
/// vector for External (caller-owned taps) and for invalid specifications.
std::vector<float> make_pulse_taps(const PulseSpec& spec);

/// Full packet length on the 998.4 MS/s work grid, including the shaping tail
/// of a non-Legacy pulse when `pulse` is non-null.
size_t packet_samples_998p4(size_t sync_repetitions,
                            size_t n_sfd,
                            size_t psdu_bytes,
                            bool insert_sts = false,
                            const PulseSpec* pulse = nullptr);

// append_ieee_fcs is an inline definition by design: the TWR QA
// (qa_uwb_twr_frame.cc) counts a "void append_ieee_fcs" definition in this
// header as the single production FCS owner.
inline void append_ieee_fcs(std::vector<uint8_t>& bytes)
{
    const uint16_t crc =
        hrp::codec::crc16_802154(bytes.data(), bytes.size());
    bytes.push_back(static_cast<uint8_t>(crc & 0xff));
    bytes.push_back(static_cast<uint8_t>((crc >> 8) & 0xff));
}

inline std::vector<uint8_t> make_random_psdu(size_t n_data,
                                             uint32_t seed,
                                             bool append_fcs)
{
    std::vector<uint8_t> out(n_data);
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> dist(0, 255);
    for (size_t i = 0; i < n_data; ++i)
        out[i] = static_cast<uint8_t>(dist(rng));
    if (append_fcs && n_data > 0)
        append_ieee_fcs(out);
    return out;
}

} } // namespace hrp::tx
} // namespace openuwb
