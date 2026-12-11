// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/phy/hrp/rx/demod_diagnostics.h>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/common/sync_kernels.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>


namespace openuwb::hrp::rx {

inline constexpr size_t kSfoPhaseBins = 8;

namespace detail {
struct Cl3TrellisTrace {
    std::vector<int8_t> bits;
    std::vector<int8_t> states;
    std::vector<float> margins;
    std::vector<uint8_t> lose_u;
};

struct PayloadDecodeWorkspace {
    std::vector<int8_t> rx_bits;
    std::vector<int8_t> decoded;
    std::vector<int8_t> rs_cw;
    std::vector<int8_t> psdu_bits;
    std::vector<float> llr0_joint;
    std::vector<float> llr1_joint;
    Cl3TrellisTrace trace;
};
} // namespace detail

// BPRF 6.81 Mb/s payload geometry (same constants as bprf_demod()).
inline constexpr size_t kChipsPerBurst = 8;
inline constexpr size_t kChipsPerSymbol = 64;
inline constexpr size_t kBpmHalfOffset = 32; // cps / 2
inline constexpr size_t kCandidateCount = 4;
inline constexpr size_t kSamplesPerChip = 2;
inline constexpr size_t kMaxTapCount = 64;
inline constexpr size_t kBlockSymbols = 64;

// Exact-CFO fused payload kernel (correlate_payload_fused_cfo below).
//
// The production CMF is 38 taps, which gives the verified 52-point payload
// template.  Half of an 8-chip burst (4 chips, 2 samples/chip) spans
// 2*(4-1) = 6 extra samples, so one half template covers 38 + 6 = 44 complex
// values.  Only 2^3 = 8 base patterns exist because the first chip of each
// half is factored out as a sign: pattern bit (c-1) flips chip c relative to
// chip 0.  The upper half is the same 8 patterns multiplied by
// exp(-j*w*8) and shifted by 8 samples.
inline constexpr size_t kFusedFastTaps = 38;
inline constexpr size_t kFusedFastLen = kFusedFastTaps + 14; // 52
inline constexpr size_t kFusedHalfTemplates = 8;
inline constexpr size_t bpm_half_span(size_t tap_count)
{
    return tap_count + kSamplesPerChip * (kChipsPerBurst / 2 - 1);
}
inline constexpr size_t kFusedHalfSpan =
    bpm_half_span(kFusedFastTaps); // 44
// Phase re-anchor interval for the exact-CFO symbol ramp (symbols).
inline constexpr size_t kFusedPhaseAnchor = 32;

// Known-hop SFO path: half-template values stored per fractional phase bin
// (8 lo patterns followed by 8 hi patterns).
inline constexpr size_t kKhLutPerBin = 2 * kFusedHalfTemplates * kFusedHalfSpan;
inline constexpr size_t kKhMaxPhaseBins = 64;

// Candidate order is fixed and is also the layout of Metrics below:
//   0: hop 0, BPM half 0
//   1: hop 0, BPM half 1
//   2: hop 1, BPM half 0
//   3: hop 1, BPM half 1
inline constexpr size_t kCandidateChipOffset[kCandidateCount] = { 0, 32, 8, 40 };

// PHR geometry (850 kb/s).  bprf_demod() again reuses one 64-chip spreading
// segment for both hops and both BPM halves, so the candidate order stays
// (hop 0, half 0), (hop 0, half 1), (hop 1, half 0), (hop 1, half 1) with
// offsets 0, cps/2 = 256, cpb = 64 and cps/2 + cpb = 320 chips.
inline constexpr size_t kPhrChipsPerBurst = 64;
inline constexpr size_t kPhrChipsPerSymbol = 512;
inline constexpr size_t kPhrSymbols = 21;
inline constexpr size_t kPhrScramOffset = 0;
inline constexpr size_t kPhrCandidateChipOffset[kCandidateCount] = { 0, 256, 64, 320 };

// Field geometry consumed by correlate_field().  `candidate_chip_offset`
// points at kCandidateCount entries in the fixed candidate order above.
struct Geometry {
    size_t chips_per_burst;
    size_t chips_per_symbol;
    size_t candidate_count;
    const size_t* candidate_chip_offset;
};

inline constexpr Geometry kPayloadGeometry = { kChipsPerBurst,
                                               kChipsPerSymbol,
                                               kCandidateCount,
                                               kCandidateChipOffset };
inline constexpr Geometry kPhrGeometry = { kPhrChipsPerBurst,
                                           kPhrChipsPerSymbol,
                                           kCandidateCount,
                                           kPhrCandidateChipOffset };

// Known-hop 2-candidate metrics.  `m0` is BPM half 0 of the known hop and `m1`
// half 1.  `z0/z1` are raw complex correlations before rot/polarity.
struct Metrics2 {
    size_t symbols = 0;
    std::vector<float> m0, m1;
    std::vector<std::complex<float>> z0, z1;

    // DD-PLL diagnostics (all zero when the loop is disabled):
    //   pll_freq_rad  final per-symbol frequency estimate (rad/symbol)
    //   pll_theta     accumulated phase applied to rot_cur (rad)
    //   pll_updates   number of symbols whose phase error was accepted
    float pll_freq_rad = 0.0f;
    float pll_theta = 0.0f;
    size_t pll_updates = 0;

    void reset(size_t count, bool want_complex = false)
    {
        symbols = count;
        m0.resize(count);
        m1.resize(count);
        if (want_complex) {
            z0.resize(count);
            z1.resize(count);
        } else {
            z0.clear();
            z1.clear();
        }
        pll_freq_rad = 0.0f;
        pll_theta = 0.0f;
        pll_updates = 0;
    }
};

// Symbol-level decision-directed PLL for the known-hop payload kernel.
//
// The payload symbol correlation is already complex, so a residual CFO can be
// tracked without touching the chips: rotate both candidate values by the
// current tracking phase, pick the stronger half, and drive a second-order PI
// loop with the normalized BPSK phase error
//   err = sign(Re(z_win)) * Im(z_win) / (|z_win| + eps).
// `min_mag_ratio` gates the update against deep fades; `max_freq_step` clamps
// the per-symbol frequency state to roughly +/- 60 kHz at the production 128
// samples/symbol (2*pi*62170/998.4e6 = 0.05 rad/symbol).
struct DdPllConfig {
    bool enable = false;
    float alpha = 0.08f;         // proportional loop gain (rad)
    float beta = 0.002f;         // residual CFO integrator gain (rad/symbol)
    float max_freq_step = 0.05f; // per-symbol frequency clamp (rad/symbol)
    float min_mag_ratio = 0.25f; // skip updates below this fraction of mag EMA
};

struct Timings {
    uint64_t template_update_us = 0;
    uint64_t correlate_us = 0;
};

struct BpmCorrelatorWorkspace {
    // One block of templates: kBlockSymbols * template_len complex values.
    // The block loop keeps this buffer L1/L2-resident for long PSDU lengths.
    std::vector<std::complex<float>> templates;
    size_t template_len = 0;

    // Exact-CFO payload kernel state.  `lut_lo` holds the 8 four-chip
    // half templates (kFusedHalfTemplates * kFusedHalfSpan) and
    // `lut_hi` the same patterns advanced by 8 samples and multiplied by
    // exp(-j*w*8).  `cir_cfo` is h[q]*exp(-j*w*q) and `burst_tpl` is the one
    // per-symbol template (52 for 38 taps, up to 78 for the generic path).
    // All are grown by ensure_bpm_buffers(), never inside the symbol loop.
    std::vector<std::complex<float>> lut_lo;
    std::vector<std::complex<float>> lut_hi;
    std::vector<std::complex<float>> cir_cfo;
    std::vector<std::complex<float>> burst_tpl;

    // Known-hop kernel state.  `kh_lut` holds 2*8 half templates (lo block
    // followed by hi block) for each fractional SFO phase
    // bin; `kh_h_w` holds the per-bin h[q]*exp(-j*w*q) used to build the
    // generic fractional template on the fly.  The integer grid
    // path keeps using lut_lo/lut_hi and never touches these.
    std::vector<std::complex<float>> kh_lut;
    std::vector<std::complex<float>> kh_h_w;
    std::vector<std::complex<float>> kh_chip_phase;

    void ensure(size_t block_symbols, size_t len)
    {
        if (template_len != len || templates.size() < block_symbols * len) {
            template_len = len;
            templates.resize(block_symbols * len);
        }
    }

    void ensure_bpm_buffers(size_t tap_count,
                          size_t chips_per_burst = kChipsPerBurst)
    {
        const size_t lut = kFusedHalfTemplates *
            bpm_half_span(std::min(tap_count, kFusedFastTaps));
        if (lut_lo.size() < lut)
            lut_lo.resize(lut);
        if (lut_hi.size() < lut)
            lut_hi.resize(lut);
        if (cir_cfo.size() < tap_count)
            cir_cfo.resize(tap_count);
        if (kh_chip_phase.size() < chips_per_burst)
            kh_chip_phase.resize(chips_per_burst);
        const size_t tpl_len =
            tap_count + kSamplesPerChip * (chips_per_burst - 1);
        if (burst_tpl.size() < tpl_len)
            burst_tpl.resize(tpl_len);
    }

    // Integer-grid known-hop kernel: identical template state to the
    // 4-candidate exact-CFO kernel, only the dot kernel differs.
    void ensure_known_hop(size_t tap_count,
                          size_t chips_per_burst = kChipsPerBurst)
    {
        ensure_bpm_buffers(tap_count, chips_per_burst);
    }

    // Fractional-phase (SFO) known-hop kernel: one lo/hi half-template LUT and
    // one h*exp(-j*w*q) ramp per phase bin.  Allocated once per packet.
    void ensure_known_hop_sfo(size_t tap_count,
                              size_t phase_bins,
                              size_t chips_per_burst = kChipsPerBurst)
    {
        ensure_bpm_buffers(tap_count, chips_per_burst);
        const size_t lut = phase_bins * 2 * kFusedHalfTemplates *
            bpm_half_span(std::min(tap_count, kFusedFastTaps));
        if (kh_lut.size() < lut)
            kh_lut.resize(lut);
        const size_t hw = phase_bins * tap_count;
        if (kh_h_w.size() < hw)
            kh_h_w.resize(hw);
    }
};

// ---------------------------------------------------------------------------
// Worker scratch: one per worker thread.  Pre-allocated at construction and
// reused across jobs to avoid per-packet allocation in the hot path.
// ---------------------------------------------------------------------------
struct DemodWorkspace {
    // ---- [Sync / Shared] ---------------------------------------------------
    std::vector<std::complex<float>> work;     // cropped frame workspace
    std::vector<std::complex<float>> derotated; // CFO-derotated frame
    std::vector<float> energy;                  // per-sample |x|^2
    std::vector<float> metric;                  // correlation metric buffer
    std::vector<std::complex<float>> corr;      // matched-filter output
    std::vector<float> soft_chips;              // soft-chip stream
    std::vector<float> cir_taps;                // CIR estimate
    std::vector<int64_t> peaks;                 // SYNC peak positions
    std::vector<float> peak_values;             // per-peak correlation metric
    std::vector<std::complex<float>> peak_corr; // per-peak complex correlation
    TimingDiagnostics timing_diag;
    DemodTelemetry telemetry;

    // Diagnostic-only replay of the legacy soft-chip FIR, segmented at the
    // decoded SFD/PHR/payload boundaries.  Never part of a formal timing run.
    bool diagnose_fir_segments = false;

    // ---- Experimental RX fast-path state ---------------------------------
    // Cached normalized SFD waveform (kron(sfd_sequence, template_wf)).
    // The key covers the template + SFD content, so the cache does not depend
    // on the temporary contents of work/corr surviving between calls.
    std::vector<std::complex<float>> sfd_template;
    uint64_t sfd_template_key = 0;

    // Cached sparse ternary CIR template (Task A2).
    SparseCirTemplate cir_template;
    // Half-rate (stride=2 acquisition) sparse template, rebuilt only when the
    // full template key changes instead of once per candidate.
    SparseCirTemplate half_cir_template;
    // Reused fold buffers for the low-SNR fold acquisition path.
    std::vector<std::complex<float>> fold_buf;
    std::vector<std::complex<float>> fold_sup_buf;
    // Stage-1 fold hot-path scratch (warm packets allocate nothing):
    //   * cand_metrics: per-candidate single-SYMBOL metrics used by the
    //     leading-edge disambiguation (2*(radius/P)+5 entries, <= 64);
    //   * lag_metrics: per-lag folded correlation metrics (<= P + 1 = 1017);
    //   * peak_indices: repetition index of every tracked SYNC peak (<= 512).
    std::vector<float> timing_fold_cand_metrics;
    std::vector<float> timing_fold_lag_metrics;
    std::vector<size_t> timing_peak_indices;
    // Unified Stage-1 CIR accumulation buffers (1024 floats each = 4 KB, L1-resident).
    std::vector<float> timing_cir_acc;
    std::vector<float> timing_cir_acc_alt;

    // Coherent SYNC average tail (last 32 SYNCs) produced while estimating the
    // CIR from the raw, unrotated rx.  `filter_softchips_from_cir`'s
    // skip_sync_fir phase alignment consumes this instead of re-reading 32
    // symbol windows from the derotated frame.
    std::vector<std::complex<float>> cir_avg_tail;
    bool cir_avg_tail_valid = false;
    // Rotation ramp reused for the deferred per-sample phase of the fused CIR
    // estimator (and the SIC Ipatov path).
    std::vector<std::complex<float>> cir_phase_rot;
    std::vector<std::complex<float>> cir_work_values;

    // Cached pre-duplicated real SYNC template for AVX2 fast dot.
    RealSyncTemplate real_sync_template;

    // ML CFO estimator zero-allocation scratch buffers.
    std::vector<std::complex<float>> cfo_sym_z;    // full-preamble symbols
    std::vector<std::complex<float>> cfo_coarse_z; // coarse centre window
    std::vector<std::complex<double>> cfo_fft_buf; // zero-padded radix-2 FFT
    std::vector<float> cfo_mag_buf;                // |z| for median clipping

    // Cached sequence data for fixed preamble code and SFD mode (Task B2).
    struct CachedSequenceState {
        size_t code_index = std::numeric_limits<size_t>::max();
        std::string sfd_mode;
        std::vector<int8_t> pcode;
        std::vector<int8_t> sfd_seq;
        std::vector<int8_t> sampled_pcode;

        struct SparseSfdEntry {
            uint32_t offset;
            int8_t sign;
        };
        std::vector<SparseSfdEntry> ns_sfd_sparse;
        size_t ns_sfd_total_chips = 0;
        float ns_sfd_norm = 0.0f;

        void update(size_t new_code_index, const char* new_sfd_mode)
        {
            const char* cur = new_sfd_mode ? new_sfd_mode : "";
            const bool code_changed = (code_index != new_code_index);
            const bool mode_changed = (sfd_mode != cur);
            if (code_changed) {
                code_index = new_code_index;
                const int8_t* pc = openuwb::hrp::GetPreambleCode(code_index);
                pcode.assign(pc, pc + openuwb::hrp::kHrpIpatovLength);
                sampled_pcode = openuwb::hrp::BuildSampledCode(pcode.data(), pcode.size());
            }
            if (mode_changed) {
                sfd_mode = cur;
                const auto sequence = openuwb::hrp::GetSfdSequenceView(new_sfd_mode);
                sfd_seq.clear();
                if (sequence.size != 0)
                    sfd_seq.assign(sequence.data, sequence.data + sequence.size);
            }
            if (code_changed || mode_changed || ns_sfd_sparse.empty()) {
                ns_sfd_sparse.clear();
                ns_sfd_total_chips = sfd_seq.size() * sampled_pcode.size();
                for (size_t i = 0; i < sfd_seq.size(); ++i) {
                    const int8_t si = sfd_seq[i];
                    if (si == 0) continue;
                    for (size_t j = 0; j < sampled_pcode.size(); ++j) {
                        const int8_t pj = sampled_pcode[j];
                        if (pj == 0) continue;
                        const int8_t val = static_cast<int8_t>(si * pj);
                        ns_sfd_sparse.push_back({ static_cast<uint32_t>(i * sampled_pcode.size() + j), val });
                    }
                }
                ns_sfd_norm = std::sqrt(static_cast<float>(ns_sfd_sparse.size()));
            }
        }

        void invalidate()
        {
            code_index = std::numeric_limits<size_t>::max();
            sfd_mode.clear();
            pcode.clear();
            sfd_seq.clear();
            sampled_pcode.clear();
            ns_sfd_sparse.clear();
            ns_sfd_total_chips = 0;
            ns_sfd_norm = 0.0f;
        }
    } cached_seq;

    // Buffer for SFD window pre-folding.
    std::vector<std::complex<float>> sfd_folded;

    // Stage-3 SFD discrete-grid flat scratch.  The grid can evaluate up to 8
    // distinct integer `round(k*period) - k*sym` deltas; each delta owns a
    // `n_sym_slots`-wide slice (<= 511 grid candidates + <= 16 SFD symbols) of
    // these flat buffers.  A warm packet therefore sizes the slices without
    // allocating; the 8 * 544 reserve covers the worst case.
    std::vector<std::complex<float>> sfd_grid_sym_corr;
    std::vector<float> sfd_grid_sym_pwr;
    std::vector<uint8_t> sfd_grid_sym_valid;

    // Retained initial timing for tail re-track conditional equivalence.
    TimingResult initial_timing;

    // Two-phase soft-chip state.  Only populated when
    // profile.rx_softchip_on_demand is enabled; the legacy full-stream path
    // never reads it.  The extension re-runs the cheap CIR estimate and
    // deterministically rebuilds the same taps/grid, so only the prefix
    // boundary and its normalization maximum must persist.
    struct SoftChipState {
        bool prepared = false;
        // soft_chips[j] represents absolute chip chip_offset + j.
        size_t chip_offset = 0;
        size_t generated = 0;
        float prefix_max = 0.0f;
        // Phase rotation frozen by the prefix pass: the phase alignment is
        // estimated once per packet and reused by the extension.
        std::complex<float> rot{ 1.0f, 0.0f };

        void reset() { *this = SoftChipState{}; }
    } softchip;

    // ---- [BPM / FEC] -------------------------------------------------------
    struct PayloadBpmState {
        size_t code_index = 0;
        size_t symbols = 0;
        std::vector<int8_t> pn;
        BpmCorrelatorWorkspace kernel;
        std::vector<int8_t> g0;
        std::vector<int8_t> g1;
        detail::PayloadDecodeWorkspace decode;
        Metrics2 metrics2;
        bool metrics2_valid = false;
        std::vector<float> biorth_m0;
        std::vector<float> biorth_m1;
    } bpm_payload;

    struct PhrBpmState {
        size_t code_index = 0;
        std::vector<int8_t> pn;
        std::vector<int8_t> g0;
        std::vector<int8_t> g1;
        bool decisions_valid = false;
        BpmCorrelatorWorkspace kernel;
        Metrics2 metrics2;
        bool metrics2_valid = false;

        void reset_decisions()
        {
            decisions_valid = false;
            g0.clear();
            g1.clear();
        }
    } bpm_phr;

    // Fractional-phase CIR bank for fused SFO tracking (8 bins x tap_count).
    std::vector<std::complex<float>> frac_cir_bank;

    // Window and rotation provenance for continuation after the first decode.
    struct CirContinuation {
        const std::complex<float>* rx = nullptr;
        size_t n = 0;
        uint64_t packet_id = 0;
        int64_t window_start = 0;
        size_t rotated_lo = 0;
        size_t rotated_hi = 0;
    } cir_continuation;

    void begin_packet()
    {
        cir_continuation = {};
        bpm_phr.reset_decisions();
        bpm_payload.metrics2_valid = false;
        bpm_phr.metrics2_valid = false;
        telemetry.reset();
    }

    void reserve(size_t n);
};

using DemodScratch = DemodWorkspace;


} // namespace openuwb::hrp::rx
