// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/phy/hrp/rx/demodulator.h>
#include "cir_estimator.h"
#include "../bpm/bpm_correlator.h"
#include "../internal/execution_plan.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>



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
    return sync_phase_gain_from_tail(sum.data(), h, taps, spread, gain);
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
    const size_t full_reps = profile.frame.sync_repetitions;
    const double period = (measured_period > 0.0)
        ? measured_period
        : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);

    // `--fused on` keeps the CIR estimator on the raw frame (per-SYNC CFO
    // scalar) and reuses its tail average for the SYNC phase on integer grids.
    // On fractional grids (|SFO| > kIntegerGridCeilingPpm), soft-chip phase
    // alignment reads the last min(32, sync_repetitions) SYNCs from `derotated`,
    // so extend `req_lo` back to cover them.
    int64_t req_lo = static_cast<int64_t>(sfd_range.lo);
    const double spc_hat =
        period / static_cast<double>(openuwb::hrp::kHrpChipsPerSymbol);
    if (!integer_chip_grid(spc_hat, kIntegerGridCeilingPpm * 1e-6)) {
        const size_t phase_reps = std::min<size_t>(32, full_reps);
        const size_t phase_first_rep = full_reps - phase_reps;
        const int64_t phase_lo =
            frame_start +
            static_cast<int64_t>(std::floor(
                static_cast<double>(phase_first_rep) * period)) -
            static_cast<int64_t>(pre) - 64;
        req_lo = std::min<int64_t>(req_lo, phase_lo);
    }

    const size_t chip_prefix = ns_sfd_prefix_chip_budget(profile);
    const int64_t chip_start = frame_start + static_cast<int64_t>(post) - 1;
    int64_t req_hi = chip_start + static_cast<int64_t>(
                         std::ceil(chip_prefix * std::max(2.0, spc_hat))) +
                     static_cast<int64_t>(tap_count) + 128;
    req_hi = std::max<int64_t>(req_hi, static_cast<int64_t>(sfd_range.hi));
    return {req_lo, req_hi};
}

SampleRange compute_predicted_single_pass_range(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const TimingResult& initial_timing,
    const SampleRange& sfd1_range)
{
    if (profile.cfo.refit_skip_rad <= 0.0)
        return SampleRange{};
    if (profile.decode.stop_after_sfd || profile.decode.stop_after_cir) {
        const int64_t slack =
            static_cast<int64_t>(4 * openuwb::hrp::kHrpSamplesPerSymbol + 64 + 128);
        return clamp_sample_range(
            static_cast<int64_t>(sfd1_range.lo) - slack,
            static_cast<int64_t>(sfd1_range.hi) + slack, n);
    }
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
    const double nominal_spc = profile.sample_rate / 499.2e6;
    const bool is_integer_grid = (std::abs(nominal_spc - 2.0) < 1e-6);
    if (is_integer_grid) {
        const auto [req_lo, req_hi] = compute_post_sfd_prefix_bounds(
            profile, cfo_timing.preamble_start_sample,
            cfo_timing.measured_period, final_sfd_range);
        return clamp_sample_range(req_lo, req_hi, n);
    }
    return SampleRange{0, n};
}

} // namespace openuwb::hrp::rx

// ---- demod_softchips.h ----

namespace openuwb::hrp::rx {
namespace {

constexpr int64_t kSyncStride = openuwb::hrp::kHrpSamplesPerSymbol;
constexpr size_t kSyncPhaseAnchorInterval = 32;

class SyncPhase {
public:
    explicit SyncPhase(double radians_per_sample) : w_(radians_per_sample)
    {
        if (w_ != 0.0) {
            steps_ = { phase_at(kSyncStride - 1), phase_at(kSyncStride),
                       phase_at(kSyncStride + 1) };
        }
    }

    std::complex<float> advance(int64_t sample, size_t repetition)
    {
        const int64_t step_index = sample - previous_ - (kSyncStride - 1);
        // Re-anchor periodically and across gaps or unusual sample grids.
        if (repetition % kSyncPhaseAnchorInterval == 0 ||
            step_index < 0 || step_index >= static_cast<int64_t>(steps_.size())) {
            alpha_ = phase_at(sample);
        } else {
            alpha_ *= steps_[static_cast<size_t>(step_index)];
        }
        previous_ = sample;
        return { static_cast<float>(alpha_.real()), static_cast<float>(alpha_.imag()) };
    }

private:
    std::complex<double> phase_at(int64_t sample) const
    {
        const double phase = -w_ * static_cast<double>(sample);
        return { std::cos(phase), std::sin(phase) };
    }

    double w_;
    std::array<std::complex<double>, 3> steps_{{
        { 1.0, 0.0 }, { 1.0, 0.0 }, { 1.0, 0.0 }
    }};
    int64_t previous_ = 0;
    std::complex<double> alpha_;
};

} // namespace

bool estimate_cir(const std::complex<float>* rx,
                  size_t n,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const TimingResult& timing,
                  const std::vector<int8_t>& preamble_code,
                  CirResult& out,
                  DemodWorkspace& workspace,
                  double cfo_hz,
                  const WorkSampleProvider* provider)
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
    if (workspace.cached_seq.code_index != profile.frame.code_index ||
        workspace.cached_seq.sampled_pcode.empty()) {
        workspace.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    ensure_sparse_cir_template(
        preamble_code.data(), preamble_code.size(), workspace.cir_template);
    if (workspace.cir_template.code_energy <= 0.0f)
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
    workspace.corr.assign(wlen + 8, std::complex<float>(0.0f, 0.0f));
    workspace.cir_avg_tail_valid = false;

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
    const int64_t tail_stride = kSyncStride;
    if (provider) {
        auto materialize = [&](int64_t lo, int64_t hi) {
            const auto range = clamp_sample_range(lo, hi, n);
            provider->ensure(range.lo, range.hi);
        };
        auto rep_start = [&](size_t k) {
            return start + std::llround(static_cast<double>(k) * period) -
                   static_cast<int64_t>(pre);
        };
        materialize(rep_start(first_rep), rep_start(first_rep + rep_count - 1) +
                                  static_cast<int64_t>(wlen));
        if (tail_n)
            materialize(start + static_cast<int64_t>(tail_k0) * tail_stride -
                            static_cast<int64_t>(pre),
                        start + static_cast<int64_t>(tail_reps - 1) * tail_stride -
                            static_cast<int64_t>(pre) + static_cast<int64_t>(tail_span));
    }
    // The tail can ride on the main SYNC loop only when every one of its
    // repetitions is inside the averaged range, lands exactly on the integer
    // grid, and keeps the full wlen window in bounds.  Otherwise the
    // standalone tail loop below re-reads the frame (unchanged behaviour).
    bool cache_sync_tail = tail_n > 0 && tail_span <= wlen &&
        tail_k0 >= first_rep && tail_k0 + tail_n <= first_rep + rep_count;
    if (cache_sync_tail) {
        for (size_t k = tail_k0; k < tail_reps; ++k) {
            const int64_t rs = start + static_cast<int64_t>(
                std::llround(static_cast<double>(k) * period));
            const int64_t lo = rs - static_cast<int64_t>(pre);
            if (rs != start + static_cast<int64_t>(k) * tail_stride ||
                lo < 0 || lo + static_cast<int64_t>(wlen) >
                              static_cast<int64_t>(n)) {
                cache_sync_tail = false;
                break;
            }
        }
    }
    if (cache_sync_tail)
        workspace.cir_avg_tail.assign(tail_span, std::complex<float>(0.0f, 0.0f));

    const bool rotate_during_average = cfo_hz != 0.0;
    const double w = rotate_during_average
        ? 2.0 * M_PI * cfo_hz / profile.sample_rate
        : 0.0;
    SyncPhase sync_phase(w);
    size_t valid = 0;
    for (size_t k = first_rep; k < first_rep + rep_count; ++k) {
        const int64_t rs = start + static_cast<int64_t>(std::llround((double)k * period));
        const int64_t lo = rs - static_cast<int64_t>(pre);
        const int64_t hi = lo + static_cast<int64_t>(wlen);
        if (lo < 0 || hi > static_cast<int64_t>(n))
            continue; // drop SYNCs clipped by the buffer edge (like MATLAB)
        if (rotate_during_average) {
            const auto alpha = sync_phase.advance(lo, valid);
            // Apply the same rotation to this SYNC in both averages.
            if (cache_sync_tail && k >= tail_k0) {
                vector_accumulate_scaled_complex_dual(
                    workspace.corr.data(), workspace.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), alpha, tail_span);
                if (wlen > tail_span) {
                    vector_accumulate_scaled_complex(
                        workspace.corr.data() + tail_span,
                        rx + static_cast<size_t>(lo) + tail_span, alpha,
                        wlen - tail_span);
                }
            } else {
                vector_accumulate_scaled_complex(
                    workspace.corr.data(), rx + static_cast<size_t>(lo), alpha,
                    wlen);
            }
        } else {
            if (cache_sync_tail && k >= tail_k0) {
                vector_accumulate_complex_dual(
                    workspace.corr.data(), workspace.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), tail_span);
                if (wlen > tail_span) {
                    vector_accumulate_complex(
                        workspace.corr.data() + tail_span,
                        rx + static_cast<size_t>(lo) + tail_span,
                        wlen - tail_span);
                }
            } else {
                vector_accumulate_complex(
                    workspace.corr.data(),
                    rx + static_cast<size_t>(lo),
                    wlen);
            }
        }
        ++valid;
    }
    if (valid == 0)
        return false;
    if (!rotate_during_average) {
        // The 1/valid scale cancels in the L2 normalization below; keep it only
        // on the legacy path so callers comparing raw averages still see it.
        const float inv = 1.0f / static_cast<float>(valid);
        vector_scale_complex(workspace.corr.data(), inv, wlen);
    } else {
        // One per-sample ramp for the whole coherent average.
        workspace.cir_phase_rot.resize(wlen);
        build_rotation_ramp(w, wlen, workspace.cir_phase_rot.data());
        vector_mul_complex(workspace.corr.data(),
                                  workspace.cir_phase_rot.data(), wlen);
    }

    if (cache_sync_tail) {
        // The first tail_span entries of the main ramp are bit-identical to a
        // fresh tail_span ramp (same 1024-block re-anchoring), so reuse it.
        if (rotate_during_average)
            vector_mul_complex(workspace.cir_avg_tail.data(),
                                      workspace.cir_phase_rot.data(), tail_span);
        workspace.cir_avg_tail_valid = true;
    } else if (tail_n > 0 && tail_span <= wlen) {
        // Fallback: standalone tail loop (non-integer grid, tail outside the
        // averaged range, or a tail window clipped by the buffer edge).
        workspace.cir_avg_tail.assign(tail_span, std::complex<float>(0.0f, 0.0f));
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
            if (rotate_during_average) {
                const auto alpha = sync_phase.advance(lo, r);
                vector_accumulate_scaled_complex(
                    workspace.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), alpha, tail_span);
            } else {
                vector_accumulate_complex(
                    workspace.cir_avg_tail.data(),
                    rx + static_cast<size_t>(lo), tail_span);
            }
        }
        if (tail_ok) {
            if (rotate_during_average) {
                build_rotation_ramp(w, tail_span,
                                           workspace.cir_phase_rot.data());
                vector_mul_complex(workspace.cir_avg_tail.data(),
                                          workspace.cir_phase_rot.data(),
                                          tail_span);
            }
            workspace.cir_avg_tail_valid = true;
        }
    }

    // ---- CIR taps: sparse ternary template correlation (Task A2). ----
    std::array<std::complex<float>, 64> stack_values{};
    std::complex<float>* values = nullptr;
    const bool raw_already_scaled = (tap_count > stack_values.size());
    if (!raw_already_scaled) {
        values = stack_values.data();
        correlate_cir_sparse_raw(workspace.corr.data(),
                                        workspace.cir_template, tap_count,
                                        values);
    } else {
        workspace.cir_work_values.resize(tap_count);
        values = workspace.cir_work_values.data();
        correlate_cir_sparse(workspace.corr.data(), workspace.cir_template,
                                    tap_count, values);
    }
    const float nrm = std::sqrt(
        openuwb::dsp::sample_power_sum(values, tap_count));
    if (!(nrm > 0.0f))
        return false;

    const float inv_energy = raw_already_scaled
        ? 1.0f
        : (1.0f / workspace.cir_template.code_energy);
    const float raw_scale =
        inv_energy * (rotate_during_average ? (1.0f / static_cast<float>(valid)) : 1.0f);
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


namespace {
bool cir_tap_power(const std::complex<float>* taps, size_t count, float* power)
{
    float total = 0.0f;
    for (size_t q = 0; q < count; ++q) {
        power[q] = std::norm(taps[q]);
        total += power[q];
    }
    return std::isfinite(total) && total > 0.0f;
}

float cir_noise_power(const float* power, size_t count,
                      size_t pre_samples, size_t peak_tap,
                      size_t min_noise_taps)
{
    const size_t pre_end = std::min({peak_tap, pre_samples, count});
    if (pre_end >= 6) {
        const size_t quiet = pre_end - 2;
        return std::accumulate(power, power + quiet, 0.0f) / quiet;
    }

    float sorted[kMaxTapCount];
    std::copy_n(power, count, sorted);
    const size_t weakest = std::min(count, min_noise_taps);
    std::sort(sorted, sorted + count);
    return std::accumulate(sorted, sorted + weakest, 0.0f) / weakest;
}
} // namespace

ActiveTapWindow select_active_tap_window(const std::complex<float>* taps,
                                        size_t tap_count, size_t pre_samples,
                                        size_t peak_tap, float sigma_mult)
{
    const ActiveTapWindow full{0, tap_count};
    float power[kMaxTapCount];
    if (!taps || tap_count > kMaxTapCount || peak_tap >= tap_count ||
        !std::isfinite(sigma_mult) || !(sigma_mult > 0.0f) ||
        !cir_tap_power(taps, tap_count, power))
        return full;

    const float threshold =
        sigma_mult * cir_noise_power(power, tap_count, pre_samples, peak_tap,
                                    std::max<size_t>(4, tap_count / 4));
    if (!(power[peak_tap] > threshold))
        return full;

    size_t lo = peak_tap > 0 ? peak_tap - 1 : 0;
    size_t hi = std::min(tap_count - 1, peak_tap + 1);
    for (size_t q = 0; q < tap_count; ++q) {
        // Keep the entire above-noise span, including all above-noise energy.
        if (power[q] > 0.0f && power[q] >= threshold) {
            lo = std::min(lo, q);
            hi = std::max(hi, q);
        }
    }

    const size_t span = hi - lo + 1;
    for (const size_t count : {8u, 16u, 24u}) {
        if (span <= count && count < tap_count) {
            const size_t center = peak_tap > count / 2 ? peak_tap - count / 2 : 0;
            const size_t min_offset = hi >= count ? hi - count + 1 : 0;
            return {std::clamp(center, min_offset,
                               std::min(lo, tap_count - count)), count};
        }
    }
    return full;
}

void denoise_cir_taps(const std::complex<float>* src,
                      size_t tap_count,
                      std::complex<float>* dst,
                      float sigma_mult, size_t min_keep,
                      size_t pre_samples, size_t peak_tap)
{
    if (!src || !dst || tap_count == 0)
        return;

    float power[kMaxTapCount];
    if (tap_count < 2 || tap_count > kMaxTapCount ||
        !cir_tap_power(src, tap_count, power)) {
        if (src != dst)
            std::copy_n(src, tap_count, dst);
        return;
    }
    // Keep the legacy result for callers that omit the pre-path geometry.
    const size_t noise_taps = pre_samples ? std::max<size_t>(4, tap_count / 4)
                                          : tap_count / 2;
    const float noise2 =
        cir_noise_power(power, tap_count, pre_samples, peak_tap, noise_taps);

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

bool build_fractional_cir_bank(const std::complex<float>* fir_taps,
                               size_t tap_count,
                               size_t phase_bins,
                               std::complex<float>* out_bank)
{
    if (fir_taps == nullptr || out_bank == nullptr)
        return false;
    if (tap_count == 0 || phase_bins == 0)
        return false;
    // Sanity bound: keeps tap_count*phase_bins far away from size_t overflow.
    if (phase_bins > (static_cast<size_t>(1) << 16))
        return false;

    // bin 0: bit-exact integer grid.
    std::copy(fir_taps, fir_taps + tap_count, out_bank);
    if (phase_bins == 1)
        return true;

    double ref_norm_sq = 0.0;
    for (size_t m = 0; m < tap_count; ++m) {
        const double re = static_cast<double>(fir_taps[m].real());
        const double im = static_cast<double>(fir_taps[m].imag());
        ref_norm_sq += re * re + im * im;
    }
    const double ref_norm = std::sqrt(ref_norm_sq);

    auto tap_value = [&](long long idx) -> std::complex<double> {
        if (idx < 0 || idx >= static_cast<long long>(tap_count))
            return std::complex<double>(0.0, 0.0);
        const std::complex<float>& v = fir_taps[static_cast<size_t>(idx)];
        return std::complex<double>(static_cast<double>(v.real()),
                                    static_cast<double>(v.imag()));
    };

    for (size_t b = 1; b < phase_bins; ++b) {
        const double delta =
            static_cast<double>(b) / static_cast<double>(phase_bins);
        std::complex<float>* dst = out_bank + b * tap_count;
        double norm_sq = 0.0;
        for (size_t m = 0; m < tap_count; ++m) {
            // Catmull-Rom interpolation of h at x = m - delta: the template
            // peak therefore moves by +delta samples.
            const double x = static_cast<double>(m) - delta;
            const double fl = std::floor(x);
            const long long i = static_cast<long long>(fl);
            const double t = x - fl;
            const double t2 = t * t;
            const double t3 = t2 * t;
            const double w0 = -0.5 * t3 + t2 - 0.5 * t;
            const double w1 = 1.5 * t3 - 2.5 * t2 + 1.0;
            const double w2 = -1.5 * t3 + 2.0 * t2 + 0.5 * t;
            const double w3 = 0.5 * t3 - 0.5 * t2;
            const std::complex<double> v =
                w0 * tap_value(i - 1) + w1 * tap_value(i) +
                w2 * tap_value(i + 1) + w3 * tap_value(i + 2);
            dst[m] = std::complex<float>(static_cast<float>(v.real()),
                                         static_cast<float>(v.imag()));
            const double re = static_cast<double>(dst[m].real());
            const double im = static_cast<double>(dst[m].imag());
            norm_sq += re * re + im * im;
        }
        const double norm = std::sqrt(norm_sq);
        if (ref_norm > 0.0 && norm > 0.0) {
            const float scale = static_cast<float>(ref_norm / norm);
            for (size_t m = 0; m < tap_count; ++m)
                dst[m] *= scale;
        }
    }
    return true;
}

void decompose_sfo_position(double pos_samples,
                                   size_t phase_bins,
                                   int64_t& int_pos,
                                   size_t& bin)
{
    int_pos = 0;
    bin = 0;
    if (phase_bins == 0)
        return;
    if (!std::isfinite(pos_samples))
        return;
    const double p = static_cast<double>(phase_bins);
    // Keep pos*phase_bins inside int64 range (well inside 2^53 as well, so
    // the nearest-grid arithmetic below stays exact).
    if (std::abs(pos_samples) > 9.0e15 / p)
        return;

    const double q = std::floor(pos_samples * p + 0.5); // nearest grid index
    const double base = std::floor(q / p);              // floor, also for q<0
    const double frac = q - base * p;
    int_pos = static_cast<int64_t>(base);
    const double clamped = std::max(0.0, std::min(p - 1.0, frac));
    bin = static_cast<size_t>(clamped);
}

} // namespace openuwb::hrp::rx
