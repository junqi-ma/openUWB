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

bool stage_softchips_from_cir(const std::complex<float>* rx,
                              size_t n,
                              const openuwb::hrp::rx::DemodConfig& profile,
                              const TimingResult& timing,
                              CirResult& out,
                              DemodScratch& scratch,
                              size_t max_chips,
                              size_t begin_chip)
{
    const bool on_demand =
        cmf_uses_on_demand(profile.decode.cmf_path) &&
        max_chips != 0;
    const bool extending = on_demand && begin_chip != 0;
    if (extending && !scratch.softchip.prepared)
        return false;
    if (on_demand && !extending)
        scratch.softchip.reset();

    const size_t pre = out.pre_samples;
    const size_t post = out.post_samples;
    const size_t tap_count = out.cir_filter_taps.size();
    const double period = timing.measured_period;
    const int64_t start = timing.preamble_start_sample;
    if (!out.ok || period <= 0.0 || start < 0 || tap_count == 0 ||
        tap_count != pre + post)
        return false;

    auto t_fir0 = std::chrono::steady_clock::now();

    // ---- Soft-chip matched filter on the chip grid. ----
    const double spc = period / static_cast<double>(openuwb::hrp::kHrpChipsPerSymbol);
    size_t n_chips = legacy_chip_budget(profile);
    if (on_demand) {
        if (max_chips < 2)
            return false;
        if (n_chips > max_chips)
            n_chips = max_chips;
    }

    const int64_t chip_start = start + static_cast<int64_t>(tap_count) -
                               static_cast<int64_t>(pre) - 1; // = start + post - 1
    const int64_t last_by_budget =
        chip_start + static_cast<int64_t>(std::ceil((double)(n_chips - 1) * spc));
    const int64_t last_chip_sample = std::min<int64_t>(static_cast<int64_t>(n), last_by_budget);
    const int64_t last_pos = last_chip_sample - 1; // inclusive, 0-based
    if (last_pos < chip_start)
        return false;
    const int64_t spc_i = std::max<int64_t>(1, std::llround(spc));
    // Integer grid unless the clock offset would drift the grid past the
    // correlation tolerance across the longest frame (see integer_chip_grid).
    // With fused SFO tracking the on-demand prefix may run on the fractional
    // grid: only the payload needs the fractional-phase CMF, but the prefix
    // path already supports interpolation, so admit it instead of falling
    // back to the full stream.  The extension path reuses the prefix and must
    // not be rejected for starting inside the fractional stream.
    const bool fractional_grid =
        !integer_chip_grid(spc, profile.decode.fused_gate_ppm * 1e-6);
    // Only a genuinely fractional grid needs the SFO-specific phase path.
    const bool sfo_active = profile.decode.fused_sfo_track && fractional_grid;
    const size_t num_chips =
        static_cast<size_t>(std::floor(
            static_cast<double>(last_pos - chip_start) / spc)) + 1;
    if (on_demand &&
        num_chips > static_cast<size_t>(std::numeric_limits<uint32_t>::max()))
        return false; // result chip counters are uint32_t

    if (extending && num_chips <= begin_chip) {
        // The PHR-derived range already fits in the prefix.  Nothing to do;
        // the existing normalized prefix remains the final stream.
        out.soft_chip_count = begin_chip;
        out.initial_chip_count = static_cast<uint32_t>(begin_chip);
        out.extended_chip_count = static_cast<uint32_t>(begin_chip);
        out.on_demand_extended = 0;
        out.samples_per_chip = spc;
        out.ok = true;
        return true;
    }

    // Causal FIR on the chip grid, rewritten for contiguous forward access:
    //   chip = sum_k conj(values[T-1-k]) * rx[base-k]
    //        = sum_q conj(values[q])     * rx[base-(T-1)+q]
    // Pre-conjugated taps h[q]=conj(values[q]) once outside the chip loop.
    // Kernels: multi-acc / VOLK / fixed-38 AVX2 (see uwb_cir_fir_simd.h).
    //
    // On-demand uses a separate output buffer: the prefix must survive the
    // extension call's CIR re-estimate (which temporarily uses scratch.corr).
    std::vector<std::complex<float>>& fir_out =
        on_demand ? scratch.softchip_corr : scratch.corr;
    fir_out.resize(num_chips);
    const int64_t fwd = static_cast<int64_t>(tap_count) - 1;

    // Stack buffers — no heap alloc in the FIR hot path.
    // h_conj[q] = conj(values[q]) for multi-acc / AVX2; values_nat for VOLK.
    alignas(32) std::complex<float> h_conj[64];
    alignas(32) std::complex<float> values_nat[64];
    if (tap_count > 64)
        return false;
    for (size_t q = 0; q < tap_count; ++q) {
        h_conj[q] = out.cir_filter_taps[q];
        values_nat[q] = std::conj(h_conj[q]);
    }
    size_t peak_idx = 0;
    float peak_mag = -1.0f;
    for (size_t q = 0; q < tap_count; ++q) {
        const float m = std::abs(values_nat[q]);
        if (m > peak_mag) {
            peak_mag = m;
            peak_idx = q;
        }
    }
    if (scratch.cached_seq.code_index != profile.frame.code_index ||
        scratch.cached_seq.sampled_pcode.empty()) {
        scratch.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    const std::vector<int8_t>& spread = scratch.cached_seq.sampled_pcode;

    // Optional sparse RAKE: choose the strongest complex CIR taps once per
    // packet. Keep indices in ascending delay order for predictable loads;
    // weights retain their estimated complex phases for coherent combining.
    alignas(32) uint8_t rake_indices[64];
    alignas(32) std::complex<float> rake_weights[64];
    const bool bypass_filter =
        profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Bypass;
    const bool use_rake =
        profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Rake ||
        (profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Auto &&
         profile.cir.rake_top_k > 0);
    const size_t rake_k = use_rake
        ? std::min(profile.cir.rake_top_k, tap_count)
        : size_t(0);
    if (rake_k > 0 && rake_k < tap_count) {
        std::array<uint8_t, 64> order{};
        for (size_t q = 0; q < tap_count; ++q)
            order[q] = static_cast<uint8_t>(q);
        std::partial_sort(order.begin(), order.begin() + rake_k,
                          order.begin() + tap_count,
                          [&](uint8_t a, uint8_t b) {
                              return std::norm(values_nat[a]) > std::norm(values_nat[b]);
                          });
        std::sort(order.begin(), order.begin() + rake_k);
        for (size_t i = 0; i < rake_k; ++i) {
            rake_indices[i] = order[i];
            rake_weights[i] = h_conj[order[i]];
        }
    }
    // The on-demand experiment is limited to the production integer-grid,
    // full-tap kernel.  The fused SFO path explicitly admits the fractional
    // grid because its payload decoder has a fractional-phase CIR bank.
    if (on_demand &&
        ((fractional_grid && !sfo_active) ||
         bypass_filter || rake_k > 0))
        return false;

    // Only NS-SFD still consumes a soft-chip stream on the fused PHR path.
    // Keep its -8-chip search halo, not a filtered copy of every SYNC.
    const bool skip_sync_fir = on_demand && !extending &&
        cmf_uses_fused_phr(profile.decode.cmf_path) && spc_i == 2;
    const size_t sync_end = profile.frame.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    // Phase alignment reads the last min(32, preamble) SYNCs.  The plain
    // integer path can restore that gain from estimate_cir's tail average;
    // under SFO the tail average is smeared by the fractional drift, so the
    // SFO path instead keeps those SYNC chips in `fir_out` and reuses the
    // normal gain estimator on the fractional grid.
    const size_t phase_sync_chips =
        (profile.frame.sync_repetitions -
         std::min<size_t>(32, profile.frame.sync_repetitions)) *
        openuwb::hrp::kHrpChipsPerSymbol;
    const size_t fir_first =
        skip_sync_fir
            ? (sfo_active
                   ? std::min(sync_end > 8 ? sync_end - 8 : 0, phase_sync_chips)
                   : (sync_end > 8 ? sync_end - 8 : 0))
            : 0;
    if (fir_first >= num_chips)
        return false;
    const bool sparse_rake = rake_k > 0 && rake_k < tap_count;
    auto clipped_chip = [&](int64_t p) {
        const int64_t window_start = p - fwd;
        if (bypass_filter) {
            const int64_t idx = window_start + static_cast<int64_t>(peak_idx);
            return idx >= 0 && idx < static_cast<int64_t>(n)
                ? rx[static_cast<size_t>(idx)] : std::complex<float>{};
        }
        return cir_fir::dot_clipped(rx, n, window_start, h_conj,
                                    sparse_rake ? rake_k : tap_count,
                                    sparse_rake ? rake_indices : nullptr);
    };
    size_t checked = 0;
    if (fractional_grid) {
        // MATLAB keeps measured_period/chips_per_symbol as a fractional
        // position and linearly interpolates the CIR-filtered stream.  Keep
        // the integer positions as FIR inputs and interpolate the two outputs.
        auto dot_at = [&](int64_t p) {
            if (bypass_filter)
                return clipped_chip(p);
            if (p >= fwd && p < static_cast<int64_t>(n)) {
                const auto* window = rx + (p - fwd);
                if (sparse_rake)
                    return cir_fir::dot_topk(window, rake_indices, rake_weights, rake_k);
                return cir_fir::dot(cir_fir::kDefaultKernel, window, h_conj,
                                    values_nat, tap_count);
            }
            return clipped_chip(p);
        };
        for (size_t i = skip_sync_fir ? fir_first : 0; i < num_chips; ++i) {
            const double pd = static_cast<double>(chip_start) +
                              static_cast<double>(i) * spc;
            const int64_t p0 = static_cast<int64_t>(std::floor(pd));
            const float frac = static_cast<float>(pd - static_cast<double>(p0));
            const std::complex<float> y0 = dot_at(p0);
            const std::complex<float> y1 = dot_at(p0 + 1);
            fir_out[i] = y0 + frac * (y1 - y0);
        }
        checked = extending ? std::min(num_chips, begin_chip) : num_chips;
        // The fractional loop writes the whole requested range; when this is
        // an extension the prefix is already normalized and only the new tail
        // is consumed below.
    } else if (chip_start < fwd) {
        const int64_t gap = fwd - chip_start;
        checked = std::min(num_chips,
                           static_cast<size_t>((gap + spc_i - 1) / spc_i));
    }
    if (extending && begin_chip < checked)
        return false; // [begin_chip, checked) would never be generated
    if (extending)
        checked = std::min(num_chips, begin_chip);
    // Edge chips: FIR window may clip below sample 0 (bounds-checked scalar).
    // A prefix call handles them once; an extension starts after them.
    for (size_t i = extending ? checked : 0;
         !fractional_grid && !skip_sync_fir && i < checked; ++i) {
        const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
        fir_out[i] = clipped_chip(p);
    }
    if (skip_sync_fir)
        checked = std::max(checked, fir_first);
    out.soft_fir_first_chip = static_cast<uint32_t>(checked);
    out.soft_fir_computed_chips = static_cast<uint32_t>(
        num_chips - (skip_sync_fir ? fir_first : (extending ? begin_chip : 0)));
    // Main body: full tap window is in-bounds.  Call the selected kernel
    // directly (no per-chip switch) so the fixed-38 AVX2 path fully inlines.
    {
        const cir_fir::Kernel fir_k = cir_fir::kDefaultKernel;
        const std::complex<float>* rx0 = rx;
        if (bypass_filter) {
            for (size_t i = checked; i < num_chips; ++i) {
                const int64_t p =
                    chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t idx = static_cast<size_t>(
                    p - fwd + static_cast<int64_t>(peak_idx));
                fir_out[i] = rx0[idx];
            }
        } else if (rake_k > 0 && rake_k < tap_count) {
            size_t i = checked;
#if UWB_CIR_FIR_HAVE_AVX2
            // Fixed Top-4/Top-8 fast path: vectorize across four outputs. The
            // load helper reads through max_q+7; keep the final boundary on
            // the scalar path when that speculative contiguous load is unsafe.
            if ((rake_k == 4 || rake_k == 8) && spc_i == 2) {
                const size_t max_q = rake_indices[rake_k - 1];
                for (; i + 4 <= num_chips; i += 4) {
                    const int64_t p =
                        chip_start + static_cast<int64_t>(i) * spc_i;
                    const size_t win = static_cast<size_t>(p - fwd);
                    if (win + max_q + 7 >= n)
                        break;
                    if (rake_k == 4)
                        cir_fir::dot_topk_x4_avx2<4>(
                            rx0 + win, rake_indices, rake_weights,
                            fir_out.data() + i);
                    else
                        cir_fir::dot_topk_x4_avx2<8>(
                            rx0 + win, rake_indices, rake_weights,
                            fir_out.data() + i);
                }
            }
#endif
            for (; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i] = cir_fir::dot_topk(
                    rx0 + win, rake_indices, rake_weights, rake_k);
            }
        } else if (fir_k == cir_fir::Kernel::Avx2Fixed &&
            tap_count == cir_fir::kDefaultTapCount) {
            size_t i = checked;
            // Four adjacent outputs share one h_conj traversal on the integer
            // grid (spc_i == 2).  The batch is only taken while the LAST
            // window (+6) stays inside the buffer; the remaining <4 chips use
            // the single-output kernel.
            if (spc_i == 2) {
                for (; i + 4 <= num_chips; i += 4) {
                    const int64_t p =
                        chip_start + static_cast<int64_t>(i) * spc_i;
                    const size_t win = static_cast<size_t>(p - fwd);
                    if (win + cir_fir::kDefaultTapCount + 6 > n)
                        break;
                    cir_fir::dot_avx2_fixed38_x4(rx0 + win, h_conj,
                                                 fir_out.data() + i);
                }
            }
            for (; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i] =
                    cir_fir::dot_avx2_fixed38(rx0 + win, h_conj, tap_count);
            }
        } else if (fir_k == cir_fir::Kernel::Volk) {
            for (size_t i = checked; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i] =
                    cir_fir::dot_volk(rx0 + win, values_nat, tap_count);
            }
        } else {
            for (size_t i = checked; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i] =
                    cir_fir::dot_multi_acc8(rx0 + win, h_conj, tap_count);
            }
        }
    }
    out.soft_fir_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_fir0)
            .count());
    auto t_post0 = std::chrono::steady_clock::now();

    // ---- Phase-align against the last min(32, preamble) SYNCs' spread code. ----
    const size_t phase_reps = std::min<size_t>(32, profile.frame.sync_repetitions);
    const size_t phase_first =
        (profile.frame.sync_repetitions - phase_reps) * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t phase_len = phase_reps * openuwb::hrp::kHrpChipsPerSymbol;
    if (phase_first + phase_len > num_chips)
        return false; // chip stream shorter than the configured preamble
    // spread[] is real ±1/0, so conj(spread)*corr = spread*corr.  Avoid % by
    // walking the 508-chip period with a running index.
    std::complex<float> rot(1.0f, 0.0f);
    if (extending) {
        // Frozen by the prefix pass: phase alignment runs once per packet.
        rot = scratch.softchip.rot;
    } else if (skip_sync_fir && !sfo_active) {
        const auto phase_begin = std::chrono::steady_clock::now();
        std::complex<float> gain{};
        bool gain_ok = false;
        // The fused CIR estimator already produced the coherent tail average
        // (last 32 SYNCs, CFO-compensated) from the raw frame.  Contract it
        // with the CIR taps instead of re-reading 32 x 1052 derotated samples.
        if (scratch.cir_avg_tail_valid &&
            scratch.cir_avg_tail.size() >= 2 * (spread.size() - 1) + tap_count) {
            gain_ok = sync_phase_gain_from_tail(
                scratch.cir_avg_tail.data(), h_conj, tap_count, spread, gain);
        }
        if (!gain_ok) {
            gain_ok = sync_phase_gain(
                rx, n,
                chip_start - fwd + static_cast<int64_t>(2 * phase_first),
                h_conj, tap_count, spread, phase_reps, scratch.work, gain);
        }
        if (!gain_ok)
            return false;
        const float ang = std::arg(gain);
        rot = std::complex<float>(std::cos(-ang), std::sin(-ang));
        scratch.softchip.rot = rot;
        out.sync_phase_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - phase_begin).count());
    } else {
        std::complex<float> gain(0.0f, 0.0f);
        size_t s = 0;
        for (size_t i = 0; i < phase_len; ++i) {
            gain += static_cast<float>(spread[s]) *
                    fir_out[phase_first + i];
            if (++s == openuwb::hrp::kHrpChipsPerSymbol)
                s = 0;
        }
        const float ang = std::arg(gain);
        rot = std::complex<float>(std::cos(-ang), std::sin(-ang));
        if (on_demand)
            scratch.softchip.rot = rot;
    }

    // Merged postprocess: compute only the rotated real component and track
    // max|real|, then normalize into soft_chips. No later stage consumes the
    // rotated complex corr stream, so writing it back wastes ~1.2 MB/packet.
    scratch.soft_chips.resize(num_chips);
    if (!extending) {
        // Preserve absolute chip coordinates; the skipped prefix is not data.
        // NS-SFD uses normalized correlation, invariant to this common scale.
        const size_t post_first = skip_sync_fir ? fir_first : 0;
        std::fill(scratch.soft_chips.begin(),
                  scratch.soft_chips.begin() + post_first, 0.0f);
        const float mx = project_soft_chips(
            fir_out.data() + post_first, scratch.soft_chips.data() + post_first,
            num_chips - post_first, rot);
        const float inv_denom = 1.0f / (mx + 1e-12f);
        for (size_t i = post_first; i < num_chips; ++i)
            scratch.soft_chips[i] *= inv_denom;
        if (on_demand) {
            scratch.softchip.prefix_max = mx;
            scratch.softchip.generated = num_chips;
            scratch.softchip.prepared = true;
            out.initial_chip_count = static_cast<uint32_t>(num_chips);
            out.extended_chip_count = 0;
            out.on_demand_extended = 0;
        }
    } else {
        // Extension: rotate only the new chips, then put the whole stream on
        // one denominator.  rescale_prefix() multiplies the already-normalized
        // prefix by (prefix_max+eps)/(final_max+eps); the new tail is scaled by
        // 1/(final_max+eps).  This equals the one-shot raw/final_max result up
        // to one float rounding on the prefix.
        const float ext_mx = project_soft_chips(
            fir_out.data() + begin_chip, scratch.soft_chips.data() + begin_chip,
            num_chips - begin_chip, rot);
        const float final_max = std::max(scratch.softchip.prefix_max, ext_mx);
        rescale_prefix(scratch.soft_chips, begin_chip,
                              scratch.softchip.prefix_max, final_max);
        const float inv_denom = 1.0f / (final_max + 1e-12f);
        for (size_t i = begin_chip; i < num_chips; ++i)
            scratch.soft_chips[i] *= inv_denom;
        scratch.softchip.prefix_max = final_max;
        scratch.softchip.generated = num_chips;
        out.initial_chip_count = static_cast<uint32_t>(begin_chip);
        out.extended_chip_count = static_cast<uint32_t>(num_chips);
        out.on_demand_extended = 1;
    }
    out.postprocess_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_post0)
            .count());

    out.soft_chip_count = num_chips;
    out.samples_per_chip = spc;
    out.ok = true;
    return true;
}

bool stage_cir_softchips(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const std::vector<int8_t>& preamble_code,
                         CirResult& out,
                         DemodScratch& scratch,
                         size_t max_chips,
                         size_t begin_chip)
{
    if (!estimate_cir(rx, n, profile, timing, preamble_code, out, scratch))
        return false;
    return stage_softchips_from_cir(rx, n, profile, timing, out, scratch,
                                    max_chips, begin_chip);
}

} // namespace openuwb::hrp::rx

// ---- demod_phr.h ----


namespace openuwb::hrp::rx::rxfusion {
bool correlate_field(const std::complex<float>* rx,
                     size_t n,
                     const std::complex<float>* fir_taps,
                     size_t tap_count,
                     int64_t chip_start,
                     size_t samples_per_chip,
                     int64_t field_start,
                     const int8_t* pn,
                     size_t symbols,
                     const Geometry& geometry,
                     int8_t polarity,
                     std::complex<float> rot,
                     Metrics& out,
                     Scratch& scratch,
                     Timings* timings)
{
    if (!rx || !fir_taps || !pn || symbols == 0 || tap_count == 0 ||
        tap_count > kMaxTapCount)
        return false;
    if (samples_per_chip != kSamplesPerChip)
        return false;
    if (chip_start < 0 || field_start < 0)
        return false;
    if (polarity != 1 && polarity != -1)
        return false;
    if (geometry.candidate_count != kCandidateCount ||
        !geometry.candidate_chip_offset)
        return false;
    if (geometry.chips_per_burst == 0 || geometry.chips_per_symbol == 0)
        return false;
    // Every candidate burst must lie inside its symbol (offset + chips_per_burst <= chips_per_symbol).
    // Compare with subtraction so the addition cannot wrap.
    if (geometry.chips_per_burst > geometry.chips_per_symbol)
        return false;
    const size_t max_allowed_offset =
        geometry.chips_per_symbol - geometry.chips_per_burst;
    size_t max_candidate_offset = 0;
    for (size_t p = 0; p < kCandidateCount; ++p) {
        const size_t off = geometry.candidate_chip_offset[p];
        if (off > max_allowed_offset)
            return false;
        if (off > max_candidate_offset)
            max_candidate_offset = off;
    }
    // Bound the template length without overflowing size_t.  The support
    // limit is the 64-chip PHR burst: 38 taps give 164 complex samples and
    // the absolute maximum is 64 + 2*63 = 190.
    const size_t max_len =
        kMaxTapCount + kSamplesPerChip * (kPhrChipsPerBurst - 1);
    if (geometry.chips_per_burst - 1 >
        (max_len - tap_count) / samples_per_chip)
        return false;
    if (geometry.chips_per_symbol > (static_cast<size_t>(1) << 30))
        return false;
    if (symbols > (static_cast<size_t>(1) << 20))
        return false;
    // The PN contract is a +/-1 sequence.  A zero would silently be treated
    // as +1 by build_template_geometry(), so reject it before producing
    // metrics.
    if (!pn_stream_is_pm1(pn, symbols * geometry.chips_per_burst))
        return false;

    const size_t len =
        template_length(tap_count, samples_per_chip, geometry.chips_per_burst);
    const int64_t spc = static_cast<int64_t>(samples_per_chip);
    // Guard the sample-coordinate product before it enters int64.  Real
    // fields use small chip indices; this only rejects absurd offsets.
    if (field_start >
        (std::numeric_limits<int64_t>::max() - chip_start) / spc)
        return false;
    // Window for symbol 0, hop 0, half 0, chip c=0.  The furthest candidate is
    // symbol symbols-1 with the maximum geometry offset across all candidates;
    // its template then spans len samples.
    const int64_t base0 = chip_start + field_start * spc -
                          static_cast<int64_t>(tap_count) + 1;
    if (base0 < 0)
        return false;
    const int64_t last_start_chip =
        static_cast<int64_t>(symbols - 1) *
            static_cast<int64_t>(geometry.chips_per_symbol) +
        static_cast<int64_t>(max_candidate_offset);
    // Compare as unsigned int64/u64 indices; base0 is non-negative and the
    // geometry bounds above keep this addition far from wrapping.
    const uint64_t add = static_cast<uint64_t>(last_start_chip) *
                             static_cast<uint64_t>(spc) +
                         static_cast<uint64_t>(len) - 1;
    const uint64_t last = static_cast<uint64_t>(base0) + add;
    if (last < static_cast<uint64_t>(base0) ||
        last >= static_cast<uint64_t>(n))
        return false;

    out.reset(symbols);
    const size_t block_symbols = std::min(kBlockSymbols, symbols);
    scratch.ensure(block_symbols, len);

    auto t_template = std::chrono::steady_clock::duration::zero();
    auto t_correlate = std::chrono::steady_clock::duration::zero();
    // No clock calls at all when the caller does not ask for timings.
    const bool want_timings = (timings != nullptr);
    std::chrono::steady_clock::time_point t0, t1, t2;

    for (size_t start = 0; start < symbols; start += kBlockSymbols) {
        const size_t count = std::min(kBlockSymbols, symbols - start);
        if (want_timings)
            t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < count; ++i) {
            build_template_geometry(
                scratch.templates.data() + i * len, fir_taps, tap_count,
                pn + (start + i) * geometry.chips_per_burst,
                geometry.chips_per_burst, samples_per_chip);
        }
        if (want_timings) {
            t1 = std::chrono::steady_clock::now();
            t_template += t1 - t0;
        }

        for (size_t i = 0; i < count; ++i) {
            const size_t s = start + i;
            const std::complex<float>* taps =
                scratch.templates.data() + i * len;
            const int64_t win0 =
                base0 + static_cast<int64_t>(s) *
                            static_cast<int64_t>(geometry.chips_per_symbol) *
                            spc;
            for (size_t p = 0; p < kCandidateCount; ++p) {
                const int64_t off =
                    static_cast<int64_t>(
                        geometry.candidate_chip_offset[p]) *
                    spc;
                const std::complex<float> m =
                    dot_template(rx + win0 + off, taps, len);
                out.complex_value[kCandidateCount * s + p] = m;
                const float re = rot.real() * m.real() -
                                 rot.imag() * m.imag();
                out.signed_value[kCandidateCount * s + p] =
                    (polarity < 0) ? -re : re;
            }
        }
        if (want_timings) {
            t2 = std::chrono::steady_clock::now();
            t_correlate += t2 - t1;
        }
    }

    if (timings) {
        timings->template_update_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_template)
                .count());
        timings->correlate_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_correlate)
                .count());
    }
    return true;
}

bool correlate_payload(const std::complex<float>* rx,
                       size_t n,
                       const std::complex<float>* fir_taps,
                       size_t tap_count,
                       int64_t chip_start,
                       size_t samples_per_chip,
                       int64_t payload_start,
                       const int8_t* pn,
                       size_t symbols,
                       int8_t polarity,
                       std::complex<float> rot,
                       Metrics& out,
                       Scratch& scratch,
                       Timings* timings)
{
    return correlate_field(rx, n, fir_taps, tap_count, chip_start,
                           samples_per_chip, payload_start, pn, symbols,
                           kPayloadGeometry, polarity, rot, out, scratch,
                           timings);
}

bool correlate_phr(const std::complex<float>* rx,
                   size_t n,
                   const std::complex<float>* fir_taps,
                   size_t tap_count,
                   int64_t chip_start,
                   size_t samples_per_chip,
                   int64_t phr_start,
                   const int8_t* pn,
                   int8_t polarity,
                   std::complex<float> rot,
                   Metrics& out,
                   Scratch& scratch,
                   Timings* timings)
{
    return correlate_field(rx, n, fir_taps, tap_count, chip_start,
                           samples_per_chip, phr_start, pn, kPhrSymbols,
                           kPhrGeometry, polarity, rot, out, scratch, timings);
}

bool correlate_payload_fused_cfo_impl(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t samples_per_chip,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    Metrics& out,
    Scratch& scratch,
    Timings* timings,
    bool write_complex,
    bool validate_pn)
{
    if (!rx_raw || !fir_taps || !pn)
        return false;
    if (polarity != 1 && polarity != -1)
        return false;
    if (!std::isfinite(cfo_w_rad) || !std::isfinite(rot.real()) ||
        !std::isfinite(rot.imag()))
        return false;
    int64_t base0 = 0;
    size_t len = 0;
    if (!payload_window_bounds(n, tap_count, chip_start, samples_per_chip,
                               payload_start, symbols, base0, len))
        return false;
    if (validate_pn && !pn_stream_is_pm1(pn, symbols * kChipsPerBurst))
        return false;

    const double w = cfo_w_rad;
    const bool has_cfo = (w != 0.0);
    const bool fast = (tap_count == kFusedFastTaps);

    scratch.ensure_fused_cfo(tap_count);
    std::complex<float>* h_w = scratch.fused_h_w.data();
    std::complex<float>* tpl = scratch.fused_tpl.data();

    using clock = std::chrono::steady_clock;
    clock::time_point t_begin;
    if (timings)
        t_begin = clock::now();

    std::complex<float> chip_phase[kChipsPerBurst];
    build_fused_tap_ramp(h_w, fir_taps, tap_count, w, chip_phase);
    if (fast) {
        build_fused_half_lut(scratch.fused_lut_lo.data(),
                             scratch.fused_lut_hi.data(), h_w, chip_phase);
    }
    clock::time_point t_templ;
    if (timings)
        t_templ = clock::now();

    // Per-packet phase of each candidate window offset (chips -> samples).
    std::complex<float> cand_phase[kCandidateCount];
    for (size_t p = 0; p < kCandidateCount; ++p) {
        if (!has_cfo) {
            cand_phase[p] = std::complex<float>(1.0f, 0.0f);
            continue;
        }
        const double ang = -w * static_cast<double>(
                                   kCandidateChipOffset[p] * samples_per_chip);
        cand_phase[p] = std::complex<float>(static_cast<float>(std::cos(ang)),
                                           static_cast<float>(std::sin(ang)));
    }

    out.reset(symbols, write_complex);

    const int64_t symbol_stride =
        static_cast<int64_t>(kChipsPerSymbol) *
        static_cast<int64_t>(samples_per_chip);
    const double dphi = -w * static_cast<double>(symbol_stride);
    const std::complex<double> step(std::cos(dphi), std::sin(dphi));
    std::complex<double> ramp(1.0, 0.0);

    const std::complex<float>* lut_lo = scratch.fused_lut_lo.data();
    const std::complex<float>* lut_hi = scratch.fused_lut_hi.data();
    const int64_t off_sample[kCandidateCount] = {
        static_cast<int64_t>(kCandidateChipOffset[0]) *
            static_cast<int64_t>(samples_per_chip),
        static_cast<int64_t>(kCandidateChipOffset[1]) *
            static_cast<int64_t>(samples_per_chip),
        static_cast<int64_t>(kCandidateChipOffset[2]) *
            static_cast<int64_t>(samples_per_chip),
        static_cast<int64_t>(kCandidateChipOffset[3]) *
            static_cast<int64_t>(samples_per_chip)
    };

    for (size_t s = 0; s < symbols; ++s) {
        std::complex<float> phase(1.0f, 0.0f);
        if (has_cfo) {
            if ((s % kFusedPhaseAnchor) == 0) {
                const double ang =
                    -w * static_cast<double>(
                             base0 + static_cast<int64_t>(s) * symbol_stride);
                ramp = std::complex<double>(std::cos(ang), std::sin(ang));
            }
            phase = std::complex<float>(static_cast<float>(ramp.real()),
                                        static_cast<float>(ramp.imag()));
            ramp *= step;
        }

        if (fast) {
            const int8_t* ps = pn + s * kChipsPerBurst;
            const float sign_lo = (ps[0] < 0) ? -1.0f : 1.0f;
            const float sign_hi = (ps[4] < 0) ? -1.0f : 1.0f;
            size_t idx_lo = 0;
            size_t idx_hi = 0;
            for (size_t c = 1; c < 4; ++c) {
                if (ps[c] != ps[0])
                    idx_lo |= (static_cast<size_t>(1) << (c - 1));
                if (ps[c + 4] != ps[4])
                    idx_hi |= (static_cast<size_t>(1) << (c - 1));
            }
            build_fused_symbol_template(tpl, lut_lo, lut_hi, idx_lo, sign_lo,
                                        idx_hi, sign_hi);
        } else {
            std::fill(tpl, tpl + len, std::complex<float>(0.0f, 0.0f));
            for (size_t c = 0; c < kChipsPerBurst; ++c) {
                const float sgn =
                    (pn[s * kChipsPerBurst + c] < 0) ? -1.0f : 1.0f;
                accumulate_scaled_complex(tpl + samples_per_chip * c, h_w,
                                          tap_count,
                                          sgn * chip_phase[c].real(),
                                          sgn * chip_phase[c].imag());
            }
        }

        const int64_t win0 =
            base0 + static_cast<int64_t>(s) * symbol_stride;
        std::complex<float> m[kCandidateCount];
        if (fast) {
            dot4_shared_fixed52(rx_raw + win0 + off_sample[0],
                                rx_raw + win0 + off_sample[1],
                                rx_raw + win0 + off_sample[2],
                                rx_raw + win0 + off_sample[3], tpl, m);
        } else {
            for (size_t p = 0; p < kCandidateCount; ++p)
                m[p] = dot_generic(rx_raw + win0 + off_sample[p], tpl, len);
        }

        for (size_t p = 0; p < kCandidateCount; ++p) {
            std::complex<float> value = m[p];
            if (has_cfo)
                value = (phase * cand_phase[p]) * m[p];
            if (write_complex)
                out.complex_value[kCandidateCount * s + p] = value;
            const float re = rot.real() * value.real() -
                             rot.imag() * value.imag();
            out.signed_value[kCandidateCount * s + p] =
                (polarity < 0) ? -re : re;
        }
    }

    if (timings) {
        const clock::time_point t_end = clock::now();
        timings->template_update_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_templ -
                                                                 t_begin)
                .count());
        timings->correlate_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end -
                                                                 t_templ)
                .count());
    }
    return true;
}

bool correlate_payload_fused_cfo(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t samples_per_chip,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    Metrics& out,
    Scratch& scratch,
    Timings* timings,
    bool write_complex)
{
    return correlate_payload_fused_cfo_impl(
        rx_raw, n, fir_taps, tap_count, chip_start, samples_per_chip,
        payload_start, pn, symbols, polarity, rot, cfo_w_rad, out, scratch,
        timings, write_complex, true);
}

void decide_bpm_impl(const Metrics& metrics,
                     std::vector<int8_t>& g0, std::vector<int8_t>& g1,
                     std::vector<float>* llr0, std::vector<float>* llr1)
{
    g0.resize(metrics.symbols);
    g1.resize(metrics.symbols);
    if (llr0) {
        llr0->resize(metrics.symbols);
        llr1->resize(metrics.symbols);
    }
    for (size_t s = 0; s < metrics.symbols; ++s) {
        const float* m = &metrics.signed_value[kCandidateCount * s];
        const auto decision = decide_bpm_symbol(m, false);
        g0[s] = decision.position;
        g1[s] = decision.polarity;
        if (llr0) {
            (*llr0)[s] = decision.position_llr;
            (*llr1)[s] = bpm_polarity_llr(m);
        }
    }
}

void decide_bpm(const Metrics& metrics,
                std::vector<int8_t>& g0,
                std::vector<int8_t>& g1)
{
    decide_bpm_impl(metrics, g0, g1, nullptr, nullptr);
}

void decide_bpm_soft(const Metrics& metrics,
                     std::vector<int8_t>& g0, std::vector<int8_t>& g1,
                     std::vector<float>& llr0, std::vector<float>& llr1)
{
    decide_bpm_impl(metrics, g0, g1, &llr0, &llr1);
}

bool correlate_payload_known_hop_fused_cfo(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    double samples_per_chip_actual,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    const DdPllConfig& pll_cfg,
    Metrics2& out,
    Scratch& scratch,
    Timings* timings,
    bool write_complex,
    const std::complex<float>* frac_cir_bank,
    size_t frac_phase_bins)
{
    if (!rx_raw || !fir_taps || !pn)
        return false;
    if (polarity != 1 && polarity != -1)
        return false;
    if (!std::isfinite(cfo_w_rad) || !std::isfinite(rot.real()) ||
        !std::isfinite(rot.imag()))
        return false;
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (symbols == 0 || symbols > (static_cast<size_t>(1) << 20))
        return false;
    if (chip_start < 0 || payload_start < 0)
        return false;
    if (!std::isfinite(samples_per_chip_actual) ||
        !(samples_per_chip_actual > 0.0))
        return false;
    if (pll_cfg.enable) {
        if (!std::isfinite(pll_cfg.alpha) || !std::isfinite(pll_cfg.beta) ||
            !std::isfinite(pll_cfg.max_freq_step) ||
            !std::isfinite(pll_cfg.min_mag_ratio) || pll_cfg.beta < 0.0f ||
            pll_cfg.max_freq_step < 0.0f || pll_cfg.min_mag_ratio < 0.0f)
            return false;
    }

    const bool sfo = (frac_cir_bank != nullptr);
    if (sfo) {
        if (frac_phase_bins == 0 || frac_phase_bins > kKhMaxPhaseBins)
            return false;
    } else if (samples_per_chip_actual !=
               static_cast<double>(kSamplesPerChip)) {
        // Non-integer spacing without a phase bank is unsupported.
        return false;
    }

    // The hop is taken from the same chip as the first half template sign, so
    // the +/-1 scan also protects the hop rule from a zero chip.
    if (!pn_stream_is_pm1(pn, symbols * kChipsPerBurst))
        return false;

    const size_t len =
        template_length(tap_count, kSamplesPerChip, kChipsPerBurst);
    const double w = cfo_w_rad;
    const bool has_cfo = (w != 0.0);
    const bool fast = (tap_count == kFusedFastTaps);
    const bool sfo_path = sfo;
    const double spc_d =
        sfo_path ? samples_per_chip_actual
                 : static_cast<double>(kSamplesPerChip);
    const size_t bins = sfo_path ? frac_phase_bins : 0;

    int64_t base0 = 0;
    double base_d = 0.0;
    const int64_t stride_i =
        static_cast<int64_t>(kChipsPerSymbol) *
        static_cast<int64_t>(kSamplesPerChip); // 128
    const double stride_d = static_cast<double>(kChipsPerSymbol) * spc_d;

    if (!sfo_path) {
        const int64_t spc = static_cast<int64_t>(kSamplesPerChip);
        if (payload_start >
            (std::numeric_limits<int64_t>::max() - chip_start) / spc)
            return false;
        const int64_t window0 = chip_start + payload_start * spc;
        base0 = window0 - static_cast<int64_t>(tap_count) + 1;
        if (base0 < 0)
            return false;
        // Furthest window: known hop 1, BPM half 1 = 16 + 64 samples.
        const int64_t max_off = 16 + 64;
        const uint64_t add =
            static_cast<uint64_t>(symbols - 1) *
                static_cast<uint64_t>(stride_i) +
            static_cast<uint64_t>(max_off) + static_cast<uint64_t>(len) - 1;
        const uint64_t last = static_cast<uint64_t>(base0) + add;
        if (last < static_cast<uint64_t>(base0) ||
            last >= static_cast<uint64_t>(n))
            return false;
        base_d = static_cast<double>(base0);
    } else {
        base_d = static_cast<double>(chip_start) +
                 static_cast<double>(payload_start) * spc_d -
                 static_cast<double>(tap_count) + 1.0;
        if (base_d < 0.0 || !std::isfinite(base_d))
            return false;
        const double last_d = base_d +
                              static_cast<double>(symbols - 1) * stride_d +
                              40.0 * spc_d; // hop 1 + half 1 = 40 chips
        if (!std::isfinite(last_d) || last_d > 9.0e15)
            return false;
        int64_t last_int = 0;
        size_t last_bin = 0;
        if (!decompose_frac_position(last_d, bins, last_int, last_bin))
            return false;
        if (last_int < 0)
            return false;
        const uint64_t last =
            static_cast<uint64_t>(last_int) + static_cast<uint64_t>(len) - 1;
        if (last >= static_cast<uint64_t>(n))
            return false;
        (void)last_bin;
    }

    scratch.ensure_known_hop(tap_count);
    if (sfo_path)
        scratch.ensure_known_hop_sfo(tap_count, bins);

    using clock = std::chrono::steady_clock;
    clock::time_point t_begin{};
    clock::time_point t_templ{};
    if (timings)
        t_begin = clock::now();

    std::complex<float> chip_phase[kChipsPerBurst];
    std::complex<float>* tpl = scratch.fused_tpl.data();
    if (!sfo_path) {
        build_fused_tap_ramp(scratch.fused_h_w.data(), fir_taps, tap_count, w,
                             chip_phase);
        if (fast) {
            build_fused_half_lut(scratch.fused_lut_lo.data(),
                                 scratch.fused_lut_hi.data(),
                                 scratch.fused_h_w.data(), chip_phase);
        }
    } else {
        for (size_t b = 0; b < bins; ++b) {
            build_fused_tap_ramp(scratch.kh_h_w.data() + b * tap_count,
                                 frac_cir_bank + b * tap_count, tap_count, w,
                                 chip_phase);
        }
        if (fast) {
            for (size_t b = 0; b < bins; ++b) {
                std::complex<float>* lo =
                    scratch.kh_lut.data() + b * kKhLutPerBin;
                std::complex<float>* hi =
                    lo + kFusedHalfTemplates * kFusedHalfSpan;
                build_fused_half_lut(lo, hi,
                                     scratch.kh_h_w.data() + b * tap_count,
                                     chip_phase);
            }
        }
    }
    if (timings)
        t_templ = clock::now();

    // Per-packet constants.  hop_phase[1] and half_phase are the same
    // single-rounded values as the 4-candidate cand_phase[] entries for chip
    // offsets 8 and 32, so the integer path stays close to bit-identical.
    std::complex<float> hop_phase[2] = {
        std::complex<float>(1.0f, 0.0f), std::complex<float>(1.0f, 0.0f)
    };
    std::complex<float> half_phase(1.0f, 0.0f);
    if (!sfo_path && has_cfo) {
        hop_phase[1] = std::complex<float>(
            static_cast<float>(std::cos(-w * 16.0)),
            static_cast<float>(std::sin(-w * 16.0)));
        half_phase = std::complex<float>(
            static_cast<float>(std::cos(-w * 64.0)),
            static_cast<float>(std::sin(-w * 64.0)));
    }
    const double dphi = -w * static_cast<double>(stride_i);
    const std::complex<double> ramp_step(std::cos(dphi), std::sin(dphi));
    std::complex<double> ramp(1.0, 0.0);
    // Step/half-phase LUTs for `sfo_path` recurrence (re-anchored every
    // kFusedPhaseAnchor symbols so trig runs ~16x less often).
    std::complex<double> sfo_step_lut[3] = {};
    std::complex<double> sfo_half_lut[3] = {};
    if (sfo_path && has_cfo) {
        for (int idx = 0; idx < 3; ++idx) {
            const double ds =
                -w * static_cast<double>(stride_i + idx - 1);
            sfo_step_lut[idx] = std::complex<double>(std::cos(ds), std::sin(ds));
            const double dh = -w * static_cast<double>(63 + idx);
            sfo_half_lut[idx] = std::complex<double>(std::cos(dh), std::sin(dh));
        }
    }
    int64_t prev_sfo_int0 = 0;

    out.reset(symbols, write_complex);

    const bool pll_on = pll_cfg.enable;
    // rot_cur is the per-symbol tracking rotation.  Polarity is applied only
    // to the final real metric, never folded into z0/z1 or the phase detector.
    std::complex<float> rot_cur = rot;
    float pll_freq = 0.0f;
    float pll_theta = 0.0f;
    float mag_ema = 0.0f;
    bool mag_init = false;
    size_t pll_updates = 0;

    for (size_t s = 0; s < symbols; ++s) {
        const int8_t* ps = pn + s * kChipsPerBurst;
        const int hop = (ps[0] < 0) ? 1 : 0;
        const float sign_lo = (ps[0] < 0) ? -1.0f : 1.0f;
        const float sign_hi = (ps[4] < 0) ? -1.0f : 1.0f;

        int64_t win0 = 0;
        int64_t win1 = 0;
        size_t bin = 0;
        std::complex<float> phase0(1.0f, 0.0f);
        std::complex<float> phase1(1.0f, 0.0f);

        if (!sfo_path) {
            if (has_cfo) {
                if ((s % kFusedPhaseAnchor) == 0) {
                    const double ang =
                        -w * static_cast<double>(
                                 base0 + static_cast<int64_t>(s) * stride_i);
                    ramp = std::complex<double>(std::cos(ang), std::sin(ang));
                }
                // Anchor at win0 + hop*16, i.e. the true half-0 window.
                phase0 = std::complex<float>(static_cast<float>(ramp.real()),
                                             static_cast<float>(ramp.imag())) *
                         hop_phase[hop];
                phase1 = phase0 * half_phase;
                ramp *= ramp_step;
            }
            win0 = base0 + static_cast<int64_t>(s) * stride_i + hop * 16;
            win1 = win0 + 64;
        } else {
            // Half 0 starts at the known-hop offset (hop*8 chips); half 1 is
            // another 32 chips later, matching the integer path.
            const double pos0 =
                base_d + static_cast<double>(s) * stride_d +
                static_cast<double>(hop * 8) * spc_d;
            int64_t int0 = 0;
            int64_t int1 = 0;
            size_t bin0 = 0;
            size_t bin1 = 0;
            if (!decompose_frac_position(pos0, bins, int0, bin0))
                return false;
            if (!decompose_frac_position(
                    pos0 + static_cast<double>(kChipsPerSymbol / 2) * spc_d,
                    bins, int1, bin1))
                return false;
            win0 = int0;
            win1 = int1;
            bin = bin0;
            (void)bin1;
            if (has_cfo) {
                if ((s % kFusedPhaseAnchor) == 0) {
                    const double ang0 = -w * static_cast<double>(int0);
                    ramp = std::complex<double>(std::cos(ang0), std::sin(ang0));
                } else {
                    const int64_t d0 = int0 - prev_sfo_int0;
                    if (d0 >= stride_i - 1 && d0 <= stride_i + 1) {
                        ramp *= sfo_step_lut[d0 - (stride_i - 1)];
                    } else {
                        const double ang0 = -w * static_cast<double>(int0);
                        ramp = std::complex<double>(std::cos(ang0),
                                                    std::sin(ang0));
                    }
                }
                prev_sfo_int0 = int0;
                phase0 = std::complex<float>(static_cast<float>(ramp.real()),
                                             static_cast<float>(ramp.imag()));
                const int64_t d1 = int1 - int0;
                if (d1 >= 63 && d1 <= 65) {
                    const std::complex<double> p1 =
                        ramp * sfo_half_lut[d1 - 63];
                    phase1 = std::complex<float>(static_cast<float>(p1.real()),
                                                 static_cast<float>(p1.imag()));
                } else {
                    const double ang1 = -w * static_cast<double>(int1);
                    phase1 = std::complex<float>(
                        static_cast<float>(std::cos(ang1)),
                        static_cast<float>(std::sin(ang1)));
                }
            }
        }

        if (fast) {
            size_t idx_lo = 0;
            size_t idx_hi = 0;
            for (size_t c = 1; c < 4; ++c) {
                if (ps[c] != ps[0])
                    idx_lo |= (static_cast<size_t>(1) << (c - 1));
                if (ps[c + 4] != ps[4])
                    idx_hi |= (static_cast<size_t>(1) << (c - 1));
            }
            const std::complex<float>* lut_lo;
            const std::complex<float>* lut_hi;
            if (sfo_path) {
                lut_lo = scratch.kh_lut.data() + bin * kKhLutPerBin;
                lut_hi = lut_lo + kFusedHalfTemplates * kFusedHalfSpan;
            } else {
                lut_lo = scratch.fused_lut_lo.data();
                lut_hi = scratch.fused_lut_hi.data();
            }
            build_fused_symbol_template(tpl, lut_lo, lut_hi, idx_lo, sign_lo,
                                        idx_hi, sign_hi);
        } else {
            const std::complex<float>* hw =
                sfo_path ? scratch.kh_h_w.data() + bin * tap_count
                         : scratch.fused_h_w.data();
            std::fill(tpl, tpl + len, std::complex<float>(0.0f, 0.0f));
            for (size_t c = 0; c < kChipsPerBurst; ++c) {
                const float sgn = (ps[c] < 0) ? -1.0f : 1.0f;
                accumulate_scaled_complex(
                    tpl + kSamplesPerChip * c, hw, tap_count,
                    sgn * chip_phase[c].real(), sgn * chip_phase[c].imag());
            }
        }

        std::complex<float> m[2];
        if (fast) {
            dot2_shared_fixed52(rx_raw + win0, rx_raw + win1, tpl, m);
        } else {
            m[0] = dot_generic(rx_raw + win0, tpl, len);
            m[1] = dot_generic(rx_raw + win1, tpl, len);
        }
        // Raw complex correlation on the same phase basis as
        // Metrics::complex_value: CFO fusion applied, rot/polarity/PLL not.
        const std::complex<float> v0 = has_cfo ? phase0 * m[0] : m[0];
        const std::complex<float> v1 = has_cfo ? phase1 * m[1] : m[1];
        if (write_complex) {
            out.z0[s] = v0;
            out.z1[s] = v1;
        }

        if (pll_on) {
            // rot_cur is the per-symbol tracked rotation (starts at rot).
            const std::complex<float> r0 = rot_cur * v0;
            const std::complex<float> r1 = rot_cur * v1;
            const float re0 = r0.real();
            const float re1 = r1.real();
            out.m0[s] = (polarity < 0) ? -re0 : re0;
            out.m1[s] = (polarity < 0) ? -re1 : re1;

            const float norm0 = std::norm(r0);
            const float norm1 = std::norm(r1);
            const std::complex<float> z_win =
                (norm0 >= norm1) ? r0 : r1;
            const float mag = std::sqrt(std::norm(z_win));
            if (!std::isfinite(mag)) {
                // Never propagate a non-finite phase error into the loop.
                continue;
            }
            if (!mag_init) {
                mag_ema = mag;
                mag_init = true;
            } else {
                mag_ema += 0.05f * (mag - mag_ema);
            }
            if (!(mag_ema > 0.0f) ||
                mag < pll_cfg.min_mag_ratio * mag_ema)
                continue;
            const float sgn = (z_win.real() >= 0.0f) ? 1.0f : -1.0f;
            const float err = (sgn * z_win.imag()) / (mag + 1e-12f);
            pll_freq += pll_cfg.beta * err;
            pll_freq = std::max(-pll_cfg.max_freq_step,
                                std::min(pll_cfg.max_freq_step, pll_freq));
            const float dtheta = pll_cfg.alpha * err + pll_freq;
            pll_theta -= dtheta;
            rot_cur *= ddpll_rot_neg(dtheta);
            ++pll_updates;
            if ((pll_updates % 64) == 0) {
                const float rmag = std::sqrt(std::norm(rot_cur));
                if (rmag > 0.0f && std::isfinite(rmag))
                    rot_cur /= rmag;
            }
        } else {
            // PLL disabled: rot_cur == rot, and the arithmetic matches the
            // 4-candidate signed_value expression exactly.
            const float re0 = rot.real() * v0.real() -
                              rot.imag() * v0.imag();
            const float re1 = rot.real() * v1.real() -
                              rot.imag() * v1.imag();
            out.m0[s] = (polarity < 0) ? -re0 : re0;
            out.m1[s] = (polarity < 0) ? -re1 : re1;
        }
    }

    out.pll_freq_rad = pll_freq;
    out.pll_theta = pll_theta;
    out.pll_updates = pll_updates;

    if (timings) {
        const clock::time_point t_end = clock::now();
        timings->template_update_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_templ -
                                                                 t_begin)
                .count());
        timings->correlate_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end -
                                                                 t_templ)
                .count());
    }
    return true;
}

bool correlate_phr_known_hop(const std::complex<float>* rx,
                             size_t n,
                             const std::complex<float>* fir_taps,
                             size_t tap_count,
                             int64_t chip_start,
                             size_t samples_per_chip,
                             int64_t phr_start,
                             const int8_t* pn,
                             int8_t polarity,
                             std::complex<float> rot,
                             Metrics2& out,
                             Scratch& scratch,
                             Timings* timings)
{
    if (!rx || !fir_taps || !pn)
        return false;
    if (polarity != 1 && polarity != -1)
        return false;
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (samples_per_chip != kSamplesPerChip)
        return false;
    if (chip_start < 0 || phr_start < 0)
        return false;
    if (!std::isfinite(rot.real()) || !std::isfinite(rot.imag()))
        return false;
    if (!pn_stream_is_pm1(pn, kPhrSymbols * kPhrChipsPerBurst))
        return false;

    const int64_t spc = static_cast<int64_t>(samples_per_chip);
    if (phr_start > (std::numeric_limits<int64_t>::max() - chip_start) / spc)
        return false;
    const size_t len = template_length(tap_count, kSamplesPerChip,
                                       kPhrChipsPerBurst);
    const int64_t base0 = chip_start + phr_start * spc -
                          static_cast<int64_t>(tap_count) + 1;
    if (base0 < 0)
        return false;
    // Furthest window: known hop 1, BPM half 1 = (64 + 256) chips.
    const int64_t max_off =
        static_cast<int64_t>(kPhrChipsPerBurst + kPhrChipsPerSymbol / 2) * spc;
    const int64_t stride_i =
        static_cast<int64_t>(kPhrChipsPerSymbol) * spc;
    const uint64_t add = static_cast<uint64_t>(kPhrSymbols - 1) *
                             static_cast<uint64_t>(stride_i) +
                         static_cast<uint64_t>(max_off) +
                         static_cast<uint64_t>(len) - 1;
    const uint64_t last = static_cast<uint64_t>(base0) + add;
    if (last < static_cast<uint64_t>(base0) || last >= static_cast<uint64_t>(n))
        return false;

    using clock = std::chrono::steady_clock;
    clock::time_point t_begin{};
    clock::time_point t_templ{};
    if (timings)
        t_begin = clock::now();

    scratch.ensure(kPhrSymbols, len);
    std::complex<float>* templates = scratch.templates.data();
    for (size_t s = 0; s < kPhrSymbols; ++s) {
        build_template_geometry(templates + s * len, fir_taps, tap_count,
                                pn + s * kPhrChipsPerBurst,
                                kPhrChipsPerBurst, kSamplesPerChip);
    }
    if (timings)
        t_templ = clock::now();

    out.reset(kPhrSymbols, true);
    for (size_t s = 0; s < kPhrSymbols; ++s) {
        const int hop =
            (pn[s * kPhrChipsPerBurst] < 0) ? 1 : 0;
        const int64_t win0 = base0 + static_cast<int64_t>(s) * stride_i +
                             static_cast<int64_t>(hop * kPhrChipsPerBurst) *
                                 spc;
        const int64_t win1 =
            win0 + static_cast<int64_t>(kPhrChipsPerSymbol / 2) * spc;
        const std::complex<float>* tpl = templates + s * len;
        // Raw complex correlation on the Metrics::complex_value phase basis:
        // no rot, no polarity.  Wave 2 consumes these 21 pilot values
        // directly, so they are always written.
        std::complex<float> z[2];
        rxfusion::dot2_shared_generic(rx + win0, rx + win1, tpl, len, z);
        const std::complex<float> z0 = z[0];
        const std::complex<float> z1 = z[1];
        out.z0[s] = z0;
        out.z1[s] = z1;
        const float re0 = rot.real() * z0.real() -
                          rot.imag() * z0.imag();
        const float re1 = rot.real() * z1.real() -
                          rot.imag() * z1.imag();
        out.m0[s] = (polarity < 0) ? -re0 : re0;
        out.m1[s] = (polarity < 0) ? -re1 : re1;
    }

    if (timings) {
        const clock::time_point t_end = clock::now();
        timings->template_update_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_templ -
                                                                 t_begin)
                .count());
        timings->correlate_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end -
                                                                 t_templ)
                .count());
    }
    return true;
}

void denoise_cir_taps(const std::complex<float>* src,
                      size_t tap_count,
                      std::complex<float>* dst,
                      float sigma_mult,
                      size_t min_keep)
{
    if (!src || !dst || tap_count == 0)
        return;
    // The stack buffers below are sized for the fused kernels' tap ceiling.
    if (tap_count > kMaxTapCount) {
        std::copy(src, src + tap_count, dst);
        return;
    }

    float power[kMaxTapCount];
    float total = 0.0f;
    for (size_t q = 0; q < tap_count; ++q) {
        if (!std::isfinite(src[q].real()) || !std::isfinite(src[q].imag())) {
            std::copy(src, src + tap_count, dst);
            return;
        }
        const float p =
            src[q].real() * src[q].real() + src[q].imag() * src[q].imag();
        power[q] = p;
        total += p;
    }
    // All-zero input (or a degenerate single tap) is copied verbatim.
    if (!(total > 0.0f) || !std::isfinite(total) || tap_count < 2) {
        std::copy(src, src + tap_count, dst);
        return;
    }

    float sorted_p[kMaxTapCount];
    std::copy(power, power + tap_count, sorted_p);
    std::sort(sorted_p, sorted_p + tap_count);

    // Average the weakest half as a robust noise-power estimate; true multipath
    // taps sort into the upper half and never bias the floor upwards.
    const size_t half = tap_count / 2;
    float noise2 = 0.0f;
    for (size_t q = 0; q < half; ++q)
        noise2 += sorted_p[q];
    noise2 /= static_cast<float>(half);

    size_t keep = (min_keep == 0) ? 1 : min_keep;
    if (keep > tap_count)
        keep = tap_count;

    // Mark the `keep` strongest taps explicitly so the threshold can never
    // delete the main path(s) even when the whole CIR is noise.
    bool retained[kMaxTapCount] = {};
    for (size_t k = 0; k < keep; ++k) {
        size_t best = tap_count;
        float best_p = -1.0f;
        for (size_t q = 0; q < tap_count; ++q) {
            if (retained[q])
                continue;
            if (power[q] > best_p) {
                best_p = power[q];
                best = q;
            }
        }
        if (best == tap_count)
            break;
        retained[best] = true;
    }

    const float threshold = sigma_mult * noise2;
    for (size_t q = 0; q < tap_count; ++q) {
        if (!retained[q] && power[q] < threshold)
            dst[q] = std::complex<float>(0.0f, 0.0f);
        else
            dst[q] = src[q];
    }
}

bool payload_window_bounds(size_t n,
                           size_t tap_count,
                           int64_t chip_start,
                           size_t samples_per_chip,
                           int64_t payload_start,
                           size_t symbols,
                           int64_t& base0,
                           size_t& len)
{
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (samples_per_chip != kSamplesPerChip)
        return false;
    if (chip_start < 0 || payload_start < 0 || symbols == 0)
        return false;
    if (symbols > (static_cast<size_t>(1) << 20))
        return false;
    const int64_t spc = static_cast<int64_t>(samples_per_chip);
    if (payload_start >
        (std::numeric_limits<int64_t>::max() - chip_start) / spc)
        return false;
    const int64_t window0 = chip_start + payload_start * spc;
    base0 = window0 - static_cast<int64_t>(tap_count) + 1;
    if (base0 < 0)
        return false;
    len = template_length(tap_count, samples_per_chip, kChipsPerBurst);
    int64_t max_candidate_offset = 0;
    for (size_t p = 0; p < kCandidateCount; ++p) {
        if (static_cast<int64_t>(kCandidateChipOffset[p]) > max_candidate_offset)
            max_candidate_offset =
                static_cast<int64_t>(kCandidateChipOffset[p]);
    }
    const int64_t last_start_chip =
        static_cast<int64_t>(symbols - 1) *
            static_cast<int64_t>(kChipsPerSymbol) +
        max_candidate_offset;
    const uint64_t add = static_cast<uint64_t>(last_start_chip) *
                             static_cast<uint64_t>(spc) +
                         static_cast<uint64_t>(len) - 1;
    const uint64_t last = static_cast<uint64_t>(base0) + add;
    if (last < static_cast<uint64_t>(base0) || last >= static_cast<uint64_t>(n))
        return false;
    return true;
}

} // namespace openuwb::hrp::rx::rxfusion

namespace openuwb::hrp::rx::detail {

bool diagnose_softchip_fir_segments(
    const std::complex<float>* rx,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t total_chips,
    double samples_per_chip,
    const NsSfdResult& ns_sfd,
    const PhrResult& phr,
    size_t payload_symbols,
    std::vector<std::complex<float>>& work,
    SoftFirSegments& out)
{
    out = SoftFirSegments{};
    if (!rx || !fir_taps || tap_count == 0 || tap_count > 64 ||
        chip_start < 0 || total_chips == 0 ||
        !(samples_per_chip > 0.0) || !std::isfinite(samples_per_chip) ||
        !ns_sfd.ok || ns_sfd.sfd_start_chip < 0 ||
        ns_sfd.sfd_end_chip < 0 || !phr.ok)
        return false;

    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    const int64_t payload_start =
        phr_start + static_cast<int64_t>(rxfusion::kPhrSymbols) *
                        static_cast<int64_t>(rxfusion::kPhrChipsPerSymbol);
    if (phr_start < 0 || payload_start < 0)
        return false;
    const int64_t payload_end =
        payload_start + static_cast<int64_t>(payload_symbols) *
                            static_cast<int64_t>(rxfusion::kChipsPerSymbol);
    if (payload_end < payload_start)
        return false;

    const int64_t total = static_cast<int64_t>(total_chips);
    auto clip = [&](int64_t value) {
        return std::min<int64_t>(total, std::max<int64_t>(0, value));
    };
    const int64_t b1 = clip(ns_sfd.sfd_start_chip);
    const int64_t b2 = std::max(b1, clip(phr_start));
    const int64_t b3 = std::max(b2, clip(payload_start));
    const int64_t b4 = std::max(b3, clip(payload_end));

    {
        const size_t sum = static_cast<size_t>(b1) +
                           static_cast<size_t>(b2 - b1) +
                           static_cast<size_t>(b3 - b2) +
                           static_cast<size_t>(b4 - b3) +
                           static_cast<size_t>(total - b4);
        if (sum != total_chips)
            return false;
    }

    // The replay mirrors the production edge/main split and kernel choice.
    const int64_t fwd = static_cast<int64_t>(tap_count) - 1;
    const int64_t spc_i = std::max<int64_t>(1, std::llround(samples_per_chip));
    const bool fractional =
        std::abs(samples_per_chip - static_cast<double>(spc_i)) > 1e-9;
    alignas(32) std::complex<float> values_nat[64];
    for (size_t q = 0; q < tap_count; ++q)
        values_nat[q] = std::conj(fir_taps[q]);
    const cir_fir::Kernel fir_k = cir_fir::kDefaultKernel;

    work.resize(total_chips);
    auto scalar_dot = [&](int64_t p) {
        std::complex<float> acc(0.0f, 0.0f);
        for (size_t q = 0; q < tap_count; ++q) {
            const int64_t idx = p - fwd + static_cast<int64_t>(q);
            if (idx >= 0 && idx < static_cast<int64_t>(n))
                acc += fir_taps[q] * rx[static_cast<size_t>(idx)];
        }
        return acc;
    };

    auto run = [&](int64_t lo, int64_t hi, uint64_t& elapsed_us,
                   size_t& chips) {
        chips = static_cast<size_t>(std::max<int64_t>(0, hi - lo));
        if (hi <= lo) {
            elapsed_us = 0;
            return;
        }
        volatile double sink = 0.0;
        const auto t0 = std::chrono::steady_clock::now();
        for (int64_t i = lo; i < hi; ++i) {
            const std::complex<float> value = [&]() {
                if (fractional) {
                    const double pd =
                        static_cast<double>(chip_start) +
                        static_cast<double>(i) * samples_per_chip;
                    const int64_t p0 = static_cast<int64_t>(std::floor(pd));
                    const float frac = static_cast<float>(pd - std::floor(pd));
                    const std::complex<float> y0 = scalar_dot(p0);
                    const std::complex<float> y1 = scalar_dot(p0 + 1);
                    return y0 + frac * (y1 - y0);
                }
                // Guard arithmetic overflow on p
                if (spc_i > 0 &&
                    i > (std::numeric_limits<int64_t>::max() - 1000 - chip_start) /
                            static_cast<int64_t>(spc_i))
                    return scalar_dot(chip_start);
                const int64_t p =
                    chip_start + i * static_cast<int64_t>(spc_i);
                if (p < fwd)
                    return scalar_dot(p);
                const int64_t p_sub_fwd = p - fwd;
                if (static_cast<uint64_t>(p_sub_fwd) >
                    std::numeric_limits<size_t>::max() - tap_count)
                    return scalar_dot(p);
                const size_t win = static_cast<size_t>(p_sub_fwd);
                // Bounded edge calculation: if the FIR window extends past the right
                // IQ bound (win + tap_count > n), safely fall back to scalar_dot()
                // which only accumulates valid in-bounds samples.
                if (win + tap_count > n)
                    return scalar_dot(p);
                if (fir_k == cir_fir::Kernel::Avx2Fixed &&
                    tap_count == cir_fir::kDefaultTapCount)
                    return cir_fir::dot_avx2_fixed38(
                        rx + win, fir_taps, tap_count);
                if (fir_k == cir_fir::Kernel::Volk)
                    return cir_fir::dot_volk(rx + win, values_nat, tap_count);
                return cir_fir::dot_multi_acc8(rx + win, fir_taps, tap_count);
            }();
            work[static_cast<size_t>(i)] = value;
            sink += value.real();
        }
        elapsed_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t0)
                .count());
        if (!std::isfinite(static_cast<double>(sink)))
            elapsed_us = 0; // keep the sink observable; unreachable in practice
    };

    run(0, b1, out.preamble_us, out.preamble_chips);
    run(b1, b2, out.sfd_us, out.sfd_chips);
    run(b2, b3, out.phr_us, out.phr_chips);
    run(b3, b4, out.payload_us, out.payload_chips);
    run(b4, total, out.extra_us, out.extra_chips);
    out.valid = true;
    return true;
}

} // namespace openuwb::hrp::rx::detail
