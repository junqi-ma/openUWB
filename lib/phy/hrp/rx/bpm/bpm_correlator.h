// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb::hrp::rx {

struct WorkSampleProvider;

struct BpmDecision {
    int8_t position;
    int8_t polarity;
    float position_llr;
};

// Candidates are in hop-major order: [half0, half1] for each hop.
// The chip-stream search starts at a finite sentinel and ignores NaN
// candidates. The fused search initializes each half with its first hop.
BpmDecision decide_bpm_symbol(const float* metrics, bool chip_stream);
float bpm_polarity_llr(const float* metrics);

// Span from the PHR start through the last symbol of the 6.81 Mb/s payload.
size_t payload_chips_needed(uint32_t psdu_len);

// Maximum stream budget, including the PHR head allowance and guard chips.
size_t full_frame_chip_budget(const DemodConfig& profile);

// Short prefix for IQ-based PHR decoding. Only SYNC and SFD need soft chips.
size_t ns_sfd_prefix_chip_budget(const DemodConfig& profile);

// Budget from the decoded PHR length, including the +2-byte search allowance
// and a tail guard, capped by the full-frame budget.
size_t frame_chip_budget(const DemodConfig& profile, int64_t sfd_end_chip,
                         uint32_t psdu_length);

// Window-origin and length validation shared by the payload kernels.  Mirrors
// correlate_bpm_field()'s uint64 bounds logic exactly: symbol 0 starts at `base0`,
// the furthest candidate window must end at or before sample n-1.
bool payload_window_bounds(size_t n,
                           size_t tap_count,
                           int64_t chip_start,
                           size_t samples_per_chip,
                           int64_t payload_start,
                           size_t symbols,
                           int64_t& base0,
                           size_t& len);

// Unified BPM field geometry specification shared by PHR and Payload.
struct BpmFieldSpec {
    size_t symbols = 0;
    size_t chips_per_burst = 0;
    size_t chips_per_symbol = 0;
    int64_t field_start_chip = 0;

    static constexpr BpmFieldSpec Phr(int64_t phr_start_chip) noexcept
    {
        return BpmFieldSpec{
            kPhrSymbols, kPhrChipsPerBurst, kPhrChipsPerSymbol, phr_start_chip};
    }

    static constexpr BpmFieldSpec Payload(int64_t payload_start_chip,
                                          size_t symbol_count) noexcept
    {
        return BpmFieldSpec{
            symbol_count, kChipsPerBurst, kChipsPerSymbol, payload_start_chip};
    }
};

struct BpmTapWindowView {
    const std::complex<float>* taps = nullptr;
    size_t count = 0;
    size_t full_count = 0; // 0 uses count
    size_t offset = 0;
    const std::complex<float>* frac_cir_bank = nullptr;
    size_t frac_phase_bins = 0;
};

struct BpmCorrelateRequest {
    const std::complex<float>* rx_raw = nullptr;
    size_t rx_size = 0;
    const WorkSampleProvider* provider = nullptr;
    BpmTapWindowView cir{};
    int64_t chip_start = 0;
    double samples_per_chip_actual = 0.0;
    BpmFieldSpec spec{};
    const int8_t* pn = nullptr;
    int8_t polarity = 1;
    std::complex<float> rot{1.0f, 0.0f};
    double cfo_w_rad = 0.0;
    DdPllConfig pll_cfg{};
    bool write_complex = false;
};

// Unified known-hop 2-candidate BPM correlation with fused CFO derotation and
// optional fractional-CIR SFO tracking (shared by PHR and Payload).
bool correlate_bpm_field(const BpmCorrelateRequest& req,
                         Metrics2& out,
                         BpmCorrelatorWorkspace& workspace,
                         Timings* timings = nullptr);

} // namespace openuwb::hrp::rx
