// SPDX-License-Identifier: GPL-3.0-or-later


// Implementations for the RX soft-chip, PHR, payload and fused-CMF stages.
// The headers keep only declarations; see include/openuwb/phy/hrp/rx/.
#include <openuwb/phy/hrp/rx/detail/stage_cir_cmf.h>
#include <openuwb/phy/hrp/rx/detail/stage_decode.h>
#include <openuwb/phy/hrp/rx/detail/execution_plan.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <utility>
#include <vector>



// Stage C1 split of stage_cmf_softchips.cc: CIR/channel preparation and
// execution-plan cold path. The CMF merge + soft-chip hot kernels remain
// in stage_cmf_softchips.cc (zero semantic change, hot loops unsplit).
// ---- rx_softchip_opt.h ----

namespace openuwb::hrp::rx {
bool sync_phase_gain(const std::complex<float>* rx, size_t n,
                     int64_t base, const std::complex<float>* h,
                     size_t taps, const std::vector<int8_t>& spread,
                     size_t reps, std::vector<std::complex<float>>& sum,
                     std::complex<float>& gain)
{
    gain = {};
    if (!rx || !h || taps == 0 || taps > 64 || spread.empty() ||
        spread.size() > 508 || reps == 0 || reps > 32 || base < -64)
        return false;
    const size_t stride = 2 * spread.size();
    const size_t span = 2 * (spread.size() - 1) + taps;
    const size_t extent = (reps - 1) * stride + span;
    // Avoid additions to a caller-controlled signed coordinate.
    if (base >= 0 && (static_cast<uint64_t>(base) > n ||
        extent > n - static_cast<size_t>(base)))
        return false;
    if (base < 0 && extent > n + static_cast<size_t>(-base))
        return false;
    sum.assign(span, std::complex<float>{});
    for (size_t r = 0; r < reps; ++r) {
        const int64_t first = base + static_cast<int64_t>(r * stride);
        const size_t lo = first < 0 ? static_cast<size_t>(-first) : 0;
        if (lo == 0 && static_cast<uint64_t>(first + span) <= n) {
            vector_accumulate_complex(sum.data(), rx + first, span);
        } else {
            for (size_t m = lo; m < span; ++m)
                sum[m] += rx[static_cast<size_t>(first + static_cast<int64_t>(m))];
        }
    }
    for (size_t c = 0; c < spread.size(); ++c) {
        if (!spread[c])
            continue;
        std::complex<float> v{};
        for (size_t q = 0; q < taps; ++q)
            v += h[q] * sum[2 * c + q];
        gain += static_cast<float>(spread[c]) * v;
    }
    return std::isfinite(gain.real()) && std::isfinite(gain.imag());
}

bool sync_phase_gain_from_tail(const std::complex<float>* tail,
                               const std::complex<float>* h,
                               size_t taps,
                               const std::vector<int8_t>& spread,
                               std::complex<float>& gain)
{
    gain = {};
    if (!tail || !h || taps == 0 || taps > 64 || spread.empty() ||
        spread.size() > 508)
        return false;
    for (size_t c = 0; c < spread.size(); ++c) {
        if (!spread[c])
            continue;
        std::complex<float> v{};
        for (size_t q = 0; q < taps; ++q)
            v += h[q] * tail[2 * c + q];
        gain += static_cast<float>(spread[c]) * v;
    }
    return std::isfinite(gain.real()) && std::isfinite(gain.imag());
}

size_t payload_chips_needed(uint32_t psdu_len)
{
    const size_t psdu_bits = static_cast<size_t>(psdu_len) * 8;
    const size_t num_blocks = (psdu_bits + 329) / 330;
    const size_t nsym = psdu_bits + 48 * num_blocks;
    return kPhrSymbols * kPhrChipsPerSymbol + nsym * kPayloadChipsPerSymbol;
}

size_t legacy_chip_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t n_shr =
        (profile.frame.sync_repetitions + kSfdSymbols) * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t n_phr_head = kLegacyPhrHeadSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t extra_bytes =
        (profile.frame.max_psdu_bytes > 12) ? (profile.frame.max_psdu_bytes - 12) : 0;
    const size_t n_extra = static_cast<size_t>(
        std::ceil(static_cast<double>(extra_bytes) *
                  kLegacyExtraChipsPerByte));
    const size_t n_guard = kLegacyGuardSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    size_t n_chips = n_shr + n_phr_head + n_extra + n_guard;
    n_chips = static_cast<size_t>(
        std::ceil(static_cast<double>(n_chips) * kLegacyBudgetFactor));
    return n_chips;
}

size_t initial_chip_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t n_preamble =
        (profile.frame.sync_repetitions + kSfdSymbols) * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t n_phr_head = kLegacyPhrHeadSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    size_t budget = static_cast<size_t>(
        std::ceil(static_cast<double>(n_preamble + n_phr_head) *
                  kLegacyBudgetFactor));
    const size_t cap = legacy_chip_budget(profile);
    return std::min(budget, cap);
}

size_t fused_phr_prefix_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t expected =
        profile.frame.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t ns_sfd_positive_shift = 8;
    const size_t sfd_len = kSfdSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    size_t budget = expected + ns_sfd_positive_shift + sfd_len + 2;
    const size_t cap = legacy_chip_budget(profile);
    return std::min(budget, cap);
}

size_t final_chip_budget(const openuwb::hrp::rx::DemodConfig& profile,
                         int64_t sfd_end_chip,
                         uint32_t psdu_length)
{
    if (sfd_end_chip < 0)
        return 0;
    const uint64_t neighbourhood =
        static_cast<uint64_t>(psdu_length) + 2u;
    const uint64_t capped_len =
        std::min<uint64_t>(neighbourhood,
                           static_cast<uint64_t>(profile.frame.max_psdu_bytes));
    uint64_t wanted = static_cast<uint64_t>(sfd_end_chip) + 1u;
    wanted += static_cast<uint64_t>(
        payload_chips_needed(static_cast<uint32_t>(capped_len)));
    wanted += static_cast<uint64_t>(kFinalGuardChips);
    const size_t cap = legacy_chip_budget(profile);
    return static_cast<size_t>(std::min<uint64_t>(
        wanted, static_cast<uint64_t>(cap)));
}

} // namespace openuwb::hrp::rx

// ---- demod_execution.h ----

namespace openuwb::hrp::rx {
std::pair<int64_t, int64_t> compute_post_sfd_prefix_bounds(
    const openuwb::hrp::rx::DemodConfig& profile,
    int64_t frame_start,
    double measured_period,
    const SampleRange& sfd_range)
{
    const size_t pre = profile.cir.pre_samples;
    const size_t post = profile.cir.post_samples;
    const size_t tap_count = pre + post;
    const size_t first_rep = profile.cir.skip_initial_repetitions;
    const size_t full_reps = profile.frame.sync_repetitions;
    const size_t rep_count = (profile.cir.repetitions > 0)
        ? std::min(profile.cir.repetitions,
                   full_reps > first_rep ? full_reps - first_rep : 0)
        : 0;
    const double period = (measured_period > 0.0)
        ? measured_period
        : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    const int64_t cir_lo = (rep_count > 0)
        ? frame_start + static_cast<int64_t>(std::llround(
                            static_cast<double>(first_rep) * period)) -
              static_cast<int64_t>(pre)
        : frame_start;

    const bool skip_sync_fir = cmf_uses_fused_phr(profile.decode.cmf_path);
    int64_t req_lo = cir_lo;
    if (!skip_sync_fir) {
        req_lo = std::min<int64_t>(req_lo,
                                   frame_start - static_cast<int64_t>(pre));
        req_lo = std::min<int64_t>(req_lo, static_cast<int64_t>(sfd_range.lo));
    } else {
        // `--fused on` keeps the CIR estimator on the raw frame (per-SYNC CFO
        // scalar) and reuses its tail average for the SYNC phase.  Nothing
        // below the SFD search window reads the preamble from `derotated`, so
        // the whole ~250k-sample preamble no longer has to be rotated.
        req_lo = static_cast<int64_t>(sfd_range.lo);
    }

    const bool phr_fusion = cmf_uses_fused_phr(profile.decode.cmf_path);
    const size_t chip_prefix = phr_fusion
        ? fused_phr_prefix_budget(profile)
        : initial_chip_budget(profile);
    const int64_t chip_start = frame_start + static_cast<int64_t>(post) - 1;
    int64_t req_hi = chip_start + static_cast<int64_t>(chip_prefix) * 2 +
                     static_cast<int64_t>(tap_count) + 128;
    if (phr_fusion) {
        const int64_t sfd_end_chip_est =
            static_cast<int64_t>(profile.frame.sync_repetitions +
                                 kSfdSymbols) *
                static_cast<int64_t>(openuwb::hrp::kHrpChipsPerSymbol) + 8;
        const int64_t phr_start_est = sfd_end_chip_est + 1;
        const int64_t phr_len =
            static_cast<int64_t>(tap_count) +
            2 * static_cast<int64_t>(rxfusion::kPhrChipsPerBurst - 1);
        const int64_t phr_hi = chip_start +
            (phr_start_est +
             static_cast<int64_t>((rxfusion::kPhrSymbols - 1) *
                                  rxfusion::kPhrChipsPerSymbol) +
             static_cast<int64_t>(rxfusion::kPhrCandidateChipOffset[3])) * 2 +
            phr_len + 64;
        req_hi = std::max(req_hi, phr_hi);
    }
    req_hi = std::max<int64_t>(req_hi, static_cast<int64_t>(sfd_range.hi));
    return {req_lo, req_hi};
}

SampleRange compute_predicted_single_pass_range(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const TimingResult& initial_timing,
    const SampleRange& sfd1_range)
{
    if (profile.cfo.refit_mode == CfoRefitMode::Always)
        return SampleRange{};
    if (profile.decode.stop_after_sfd || profile.decode.stop_after_cir) {
        const int64_t slack =
            static_cast<int64_t>(4 * openuwb::hrp::kHrpSamplesPerSymbol + 64 + 128);
        return clamp_sample_range(
            static_cast<int64_t>(sfd1_range.lo) - slack,
            static_cast<int64_t>(sfd1_range.hi) + slack, n);
    }
    const bool on_demand = cmf_uses_on_demand(profile.decode.cmf_path);
    if (!profile.decode.stop_after_sfd && !on_demand)
        return SampleRange{0, n};
    const auto [u_lo, u_hi] = compute_post_sfd_prefix_bounds(
        profile, initial_timing.preamble_start_sample,
        initial_timing.measured_period, sfd1_range);
    const int64_t slack =
        static_cast<int64_t>(4 * openuwb::hrp::kHrpSamplesPerSymbol + 64 + 128);
    return clamp_sample_range(u_lo - slack, u_hi + slack, n);
}

SampleRange compute_cir_only_rotation_range(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const TimingResult& cfo_timing,
    const SampleRange& final_sfd_range)
{
    // `--stop-after-cir on` calls estimate_cir() directly on the raw frame with
    // the CFO applied per SYNC, so the CIR windows never read `derotated`.
    // Only the SFD search window has to be rotated.
    (void)profile;
    (void)cfo_timing;
    return clamp_sample_range(static_cast<int64_t>(final_sfd_range.lo),
                              static_cast<int64_t>(final_sfd_range.hi), n);
}

SampleRange compute_anchored_prefix_range(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    bool integer_grid_ok,
    const TimingResult& cfo_timing,
    const SampleRange& final_sfd_range)
{
    if (profile.decode.stop_after_sfd) {
        return clamp_sample_range(
            static_cast<int64_t>(final_sfd_range.lo),
            static_cast<int64_t>(final_sfd_range.hi), n);
    }
    if (profile.decode.stop_after_cir) {
        return compute_cir_only_rotation_range(
            n, profile, cfo_timing, final_sfd_range);
    }
    const bool on_demand = cmf_uses_on_demand(profile.decode.cmf_path);
    const double nominal_spc = profile.sample_rate / 499.2e6;
    const bool is_integer_grid = (std::abs(nominal_spc - 2.0) < 1e-6);
    if (on_demand && is_integer_grid && integer_grid_ok) {
        const auto [req_lo, req_hi] = compute_post_sfd_prefix_bounds(
            profile, cfo_timing.preamble_start_sample,
            cfo_timing.measured_period, final_sfd_range);
        return clamp_sample_range(req_lo, req_hi, n);
    }
    return SampleRange{0, n};
}

SampleRange compute_ondemand_extension_rotation_range(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const TimingResult& timing,
    size_t cir_tap_count,
    size_t final_budget,
    size_t already_rotated_hi)
{
    const int64_t chip_start = timing.preamble_start_sample +
        static_cast<int64_t>(cir_tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    const int64_t last_pos =
        chip_start + static_cast<int64_t>(final_budget) * 2 +
        static_cast<int64_t>(cir_tap_count) + 64;
    const size_t pay_lo = already_rotated_hi;
    const size_t pay_hi = static_cast<size_t>(
        std::min<int64_t>(static_cast<int64_t>(n), last_pos));
    if (pay_hi <= pay_lo)
        return SampleRange{};
    return SampleRange{pay_lo, pay_hi};
}

PacketExecutionPlan plan_packet_execution(
    const openuwb::hrp::rx::DemodConfig& profile, const TimingResult& timing)
{
    PacketExecutionPlan plan;
    plan.effective_profile = profile;
    const bool cfg_supports_on_demand =
        profile.cir.rake_top_k == 0 &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Rake &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Bypass;
    if (!cfg_supports_on_demand) {
        plan.effective_profile.decode.cmf_path = CmfPathMode::LegacyDense;
        plan.effective_profile.decode.fused_sfo_track = false;
    }
    if (cmf_uses_on_demand(plan.effective_profile.decode.cmf_path)) {
        const double spc_hat = (timing.measured_period > 0.0)
            ? timing.measured_period / static_cast<double>(openuwb::hrp::kHrpChipsPerSymbol)
            : 0.0;
        const bool int_ok =
            integer_chip_grid(spc_hat, profile.decode.fused_gate_ppm * 1e-6);
        if (profile.decode.fused_sfo_track) {
            // The fused SFO path keeps the on-demand prefix and tracks the
            // fractional payload phase with the 8-bin CIR bank.  Accept the
            // full +-65 ppm the bank is sized for; a larger offset still falls
            // back to the legacy fractional full stream.  On an integer grid
            // the SFO machinery is pure overhead, so it is switched off.
            const double lo = 2.0 * (1.0 - 65e-6);
            const double hi = 2.0 * (1.0 + 65e-6);
            const bool sfo_ok = spc_hat >= lo && spc_hat <= hi;
            plan.integer_grid_ok = int_ok || sfo_ok;
            if (plan.integer_grid_ok && int_ok)
                plan.effective_profile.decode.fused_sfo_track = false;
        } else {
            plan.integer_grid_ok = int_ok;
        }
        if (!plan.integer_grid_ok) {
            plan.effective_profile.decode.cmf_path = CmfPathMode::LegacyDense;
            plan.effective_profile.decode.fused_sfo_track = false;
        }
    }
    return plan;
}

} // namespace openuwb::hrp::rx

// ---- demod_softchips.h ----

namespace openuwb::hrp::rx {
bool estimate_cir(const std::complex<float>* rx,
                  size_t n,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const TimingResult& timing,
                  const std::vector<int8_t>& preamble_code,
                  CirResult& out,
                  DemodScratch& scratch,
                  double cfo_hz)
{
    out = CirResult{};
    auto t_cir0 = std::chrono::steady_clock::now();
    const size_t pre = profile.cir.pre_samples;
    const size_t post = profile.cir.post_samples;
    const size_t tap_count = pre + post;
    const double period = timing.measured_period;
    const int64_t start = timing.preamble_start_sample;
    if (period <= 0.0 || start < 0 || preamble_code.empty() || tap_count == 0)
        return false;

    // ---- Build (or reuse) the sparse sampled code (508 spread x2 -> 1016, zeros on the
    //      odd samples), matching MATLAB buildUwbReference.sampled_code. ----
    if (scratch.cached_seq.code_index != profile.frame.code_index ||
        scratch.cached_seq.sampled_pcode.empty()) {
        scratch.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    ensure_sparse_cir_template(
        preamble_code.data(), preamble_code.size(), scratch.cir_template);
    if (scratch.cir_template.code_energy <= 0.0f)
        return false;
    const size_t code_len = 2 * openuwb::hrp::kHrpChipsPerSymbol; // 1016

    // ---- Coherently average the aligned SYNC windows. ----
    const size_t available = std::min(
        timing.cir_grid_repetitions ? timing.cir_grid_repetitions : timing.detected_peaks,
        profile.frame.sync_repetitions);
    if (available == 0 || profile.cir.skip_initial_repetitions >= available)
        return false;
    const size_t first_rep = profile.cir.skip_initial_repetitions;
    const size_t rep_count = std::min(profile.cir.repetitions,
                                      available - first_rep);
    if (rep_count == 0)
        return false;
    // Match acceleration/estimateCir.m's explicit-skip branch: begin after
    // cir_skip_initial_repetitions and consume at most cir_repetitions.
    // The runtime profile sets count=preamble-skip when all remaining SYNCs
    // should participate.

    const size_t wlen = code_len + tap_count - 1; // 1053
    // A few zero-padded complex samples let the widest sparse kernel finish
    // without a scalar tail.
    scratch.corr.assign(wlen + 8, std::complex<float>(0.0f, 0.0f));
    scratch.cir_avg_tail_valid = false;

    // ---- Tail average for `sync_phase_gain` reuse. ----
    // Mirrors its exact integer grid (stride 2*chips_per_symbol) and span so
    // the phase statistic is the same one the soft-chip stage used to
    // recompute from the frame.  Filled for cfo_hz == 0 too: when the caller
    // already passes a derotated frame the windows are simply summed directly,
    // and the soft-chip stage can always consume the result.
    const size_t tail_reps = profile.frame.sync_repetitions;
    const size_t tail_n = profile.decode.stop_after_cir
        ? 0
        : std::min<size_t>(32, tail_reps);
    const size_t tail_span = 2 * (openuwb::hrp::kHrpChipsPerSymbol - 1) + tap_count;
    const size_t tail_k0 = tail_reps - tail_n;
    const int64_t tail_stride =
        static_cast<int64_t>(2 * openuwb::hrp::kHrpChipsPerSymbol);
    // The tail can ride on the main SYNC loop only when every one of its
    // repetitions is inside the averaged range, lands exactly on the integer
    // grid, and keeps the full wlen window in bounds.  Otherwise the
    // standalone tail loop below re-reads the frame (unchanged behaviour).
    bool fused_tail = tail_n > 0 && tail_span <= wlen &&
        tail_k0 >= first_rep && tail_k0 + tail_n <= first_rep + rep_count;
    if (fused_tail) {
        for (size_t k = tail_k0; k < tail_reps; ++k) {
            const int64_t rs = start + static_cast<int64_t>(
                std::llround(static_cast<double>(k) * period));
            const int64_t lo = rs - static_cast<int64_t>(pre);
            if (rs != start + static_cast<int64_t>(k) * tail_stride ||
                lo < 0 || lo + static_cast<int64_t>(wlen) >
                              static_cast<int64_t>(n)) {
                fused_tail = false;
                break;
            }
        }
    }
    if (fused_tail)
        scratch.cir_avg_tail.assign(tail_span, std::complex<float>(0.0f, 0.0f));

    const bool fused_rotation = cfo_hz != 0.0;
    const double w = fused_rotation
        ? 2.0 * M_PI * cfo_hz / profile.sample_rate
        : 0.0;
    size_t valid = 0;
    for (size_t k = first_rep; k < first_rep + rep_count; ++k) {
        const int64_t rs = start + static_cast<int64_t>(std::llround((double)k * period));
        const int64_t lo = rs - static_cast<int64_t>(pre);
        const int64_t hi = lo + static_cast<int64_t>(wlen);
        if (lo < 0 || hi > static_cast<int64_t>(n))
            continue; // drop SYNCs clipped by the buffer edge (like MATLAB)
        if (fused_rotation) {
            const double phase = -w * static_cast<double>(lo);
            const std::complex<float> alpha(
                static_cast<float>(std::cos(phase)),
                static_cast<float>(std::sin(phase)));
            // Same window, same per-SYNC scalar, same ascending SYNC order as
            // the standalone tail loop: the tail average is bit-identical.
            if (fused_tail && k >= tail_k0) {
                vector_accumulate_scaled_complex_dual(
                    scratch.corr.data(), scratch.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), alpha, tail_span);
                if (wlen > tail_span) {
                    vector_accumulate_scaled_complex(
                        scratch.corr.data() + tail_span,
                        rx + static_cast<size_t>(lo) + tail_span, alpha,
                        wlen - tail_span);
                }
            } else {
                vector_accumulate_scaled_complex(
                    scratch.corr.data(), rx + static_cast<size_t>(lo), alpha,
                    wlen);
            }
        } else {
            if (fused_tail && k >= tail_k0) {
                vector_accumulate_complex_dual(
                    scratch.corr.data(), scratch.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), tail_span);
                if (wlen > tail_span) {
                    vector_accumulate_complex(
                        scratch.corr.data() + tail_span,
                        rx + static_cast<size_t>(lo) + tail_span,
                        wlen - tail_span);
                }
            } else {
                vector_accumulate_complex(
                    scratch.corr.data(),
                    rx + static_cast<size_t>(lo),
                    wlen);
            }
        }
        ++valid;
    }
    if (valid == 0)
        return false;
    if (!fused_rotation) {
        // The 1/valid scale cancels in the L2 normalization below; keep it only
        // on the legacy path so callers comparing raw averages still see it.
        const float inv = 1.0f / static_cast<float>(valid);
        vector_scale_complex(scratch.corr.data(), inv, wlen);
    } else {
        // One per-sample ramp for the whole coherent average.
        scratch.cir_phase_rot.resize(wlen);
        build_rotation_ramp(w, wlen, scratch.cir_phase_rot.data());
        vector_mul_complex(scratch.corr.data(),
                                  scratch.cir_phase_rot.data(), wlen);
    }

    if (fused_tail) {
        // The first tail_span entries of the main ramp are bit-identical to a
        // fresh tail_span ramp (same 1024-block re-anchoring), so reuse it.
        if (fused_rotation)
            vector_mul_complex(scratch.cir_avg_tail.data(),
                                      scratch.cir_phase_rot.data(), tail_span);
        scratch.cir_avg_tail_valid = true;
    } else if (tail_n > 0 && tail_span <= wlen) {
        // Fallback: standalone tail loop (non-integer grid, tail outside the
        // averaged range, or a tail window clipped by the buffer edge).
        scratch.cir_avg_tail.assign(tail_span, std::complex<float>(0.0f, 0.0f));
        bool tail_ok = true;
        for (size_t r = 0; r < tail_n; ++r) {
            const size_t k = tail_reps - tail_n + r;
            const int64_t lo = start - static_cast<int64_t>(pre) +
                static_cast<int64_t>(k) * tail_stride;
            if (lo < 0 || lo + static_cast<int64_t>(tail_span) >
                              static_cast<int64_t>(n)) {
                tail_ok = false;
                break;
            }
            if (fused_rotation) {
                const double phase = -w * static_cast<double>(lo);
                const std::complex<float> alpha(
                    static_cast<float>(std::cos(phase)),
                    static_cast<float>(std::sin(phase)));
                vector_accumulate_scaled_complex(
                    scratch.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), alpha, tail_span);
            } else {
                vector_accumulate_complex(
                    scratch.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), tail_span);
            }
        }
        if (tail_ok) {
            if (fused_rotation) {
                build_rotation_ramp(w, tail_span,
                                           scratch.cir_phase_rot.data());
                vector_mul_complex(scratch.cir_avg_tail.data(),
                                          scratch.cir_phase_rot.data(),
                                          tail_span);
            }
            scratch.cir_avg_tail_valid = true;
        }
    }

    // ---- CIR taps: sparse ternary template correlation (Task A2). ----
    std::array<std::complex<float>, 64> stack_values{};
    std::complex<float>* values = nullptr;
    const bool raw_already_scaled = (tap_count > stack_values.size());
    if (!raw_already_scaled) {
        values = stack_values.data();
        correlate_cir_sparse_raw(scratch.corr.data(),
                                        scratch.cir_template, tap_count,
                                        values);
    } else {
        scratch.cir_work_values.resize(tap_count);
        values = scratch.cir_work_values.data();
        correlate_cir_sparse(scratch.corr.data(), scratch.cir_template,
                                    tap_count, values);
    }
    const float nrm = std::sqrt(
        openuwb::dsp::sample_power_sum(values, tap_count));
    if (!(nrm > 0.0f))
        return false;

    const float inv_energy = raw_already_scaled
        ? 1.0f
        : (1.0f / scratch.cir_template.code_energy);
    const float raw_scale =
        inv_energy * (fused_rotation ? (1.0f / static_cast<float>(valid)) : 1.0f);
    out.cir_raw_taps.resize(tap_count);
    for (size_t i = 0; i < tap_count; ++i)
        out.cir_raw_taps[i] = values[i] * raw_scale;
    out.raw_l2_norm = nrm * raw_scale;
    out.valid_repetitions = valid;
    out.cir_axis_origin = start;

    for (size_t i = 0; i < tap_count; ++i)
        values[i] /= (nrm + 1e-12f);

    size_t peak_idx = 0;
    float peak_mag = -1.0f;
    for (size_t i = 0; i < tap_count; ++i) {
        const float m = std::abs(values[i]);
        if (m > peak_mag) {
            peak_mag = m;
            peak_idx = i;
        }
    }
    out.first_path_sample =
        static_cast<size_t>(std::max<int64_t>(0, start + (int64_t)peak_idx - (int64_t)pre));
    out.pre_samples = pre;
    out.post_samples = post;
    out.cir_peak_metric = peak_mag;
    out.peak_tap = peak_idx;
    out.cir_values.resize(tap_count);
    out.cir_filter_taps.resize(tap_count);
    out.cir_norm_taps.resize(tap_count);
    for (size_t i = 0; i < tap_count; ++i) {
        out.cir_values[i] = values[i].real(); // golden CIR is real (Q=0 channel)
        out.cir_filter_taps[i] = std::conj(values[i]);
        out.cir_norm_taps[i] = values[i];
    }
    out.cir_estimate_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_cir0)
            .count());
    out.ok = true;
    return true;
}

} // namespace openuwb::hrp::rx
