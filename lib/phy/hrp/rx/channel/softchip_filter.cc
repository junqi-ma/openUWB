// SPDX-License-Identifier: GPL-3.0-or-later
#include "cir_estimator.h"
#include "../bpm/bpm_correlator.h"
#include "cir_fir_kernels.h"
#include "../sync/sfd_locator.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>

namespace openuwb::hrp::rx {

namespace {

// Same epsilon as estimate_cir_and_softchips(): inv_denom = 1/(max + eps).
inline constexpr float kNormalizationEps = 1e-12f;

// Project a chip range onto the recovered SYNC phase and return its peak
// magnitude so the caller can normalize a prefix or update the full stream.
inline float project_soft_chips(const std::complex<float>* fir,
                                float* chips,
                                size_t count,
                                std::complex<float> rotation)
{
    const float rr = rotation.real();
    const float ri = rotation.imag();
    float peak = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const float chip = fir[i].real() * rr - fir[i].imag() * ri;
        chips[i] = chip;
        const float mag = chip >= 0.0f ? chip : -chip;
        if (mag > peak)
            peak = mag;
    }
    return peak;
}

// ---------------------------------------------------------------------------
// Two-phase normalization.
//
// estimate_cir_and_softchips() normalizes the real rotated chips by 1/(max|r|+eps)
// over the whole generated stream.  The on-demand path must decode NS-SFD and
// PHR before the payload range exists, so the prefix is normalized by its own
// visible maximum.  Once the extension has been generated, every chip must
// share one denominator: multiply the already-normalized prefix by
//
//     (prefix_max + eps) / (final_max + eps)
//
// and the extension chunk by 1/(final_max + eps).  This equals the one-shot
// raw/final_max normalization up to one float rounding per prefix sample.
//
// Contract: final_max >= prefix_max (the caller computes
// final_max = max(prefix_max, extension_max)).  If prefix_max == final_max
// the ratio is exactly 1.0f, so the prefix is left bit-identical; if the
// contract is violated the function is a no-op rather than an amplifier.
// The epsilon matches estimate_cir_and_softchips() and is what makes the two-phase
// result equal the one-shot result including the +1e-12 denominator offset.
// ---------------------------------------------------------------------------
inline void rescale_prefix(std::vector<float>& chips,
                           size_t prefix_count,
                           float prefix_max,
                           float final_max)
{
    if (prefix_count == 0 || !(final_max > prefix_max))
        return;
    const float ratio = (prefix_max + kNormalizationEps) /
                        (final_max + kNormalizationEps);
    for (size_t i = 0; i < prefix_count; ++i)
        chips[i] *= ratio;
}

} // namespace

bool filter_softchips_from_cir(const std::complex<float>* rx,
                              size_t n,
                              const openuwb::hrp::rx::DemodConfig& profile,
                              const TimingResult& timing,
                              CirResult& out,
                              DemodWorkspace& workspace,
                              size_t max_chips,
                              size_t begin_chip)
{
    const bool on_demand = max_chips != 0;
    const bool extending = on_demand && begin_chip != 0;
    if (extending && (!workspace.softchip.prepared ||
                      begin_chip < workspace.softchip.chip_offset))
        return false;
    if (!extending)
        workspace.softchip.reset();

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
    size_t n_chips = full_frame_chip_budget(profile);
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
        !integer_chip_grid(spc, kIntegerGridCeilingPpm * 1e-6);
    // Only a genuinely fractional grid needs the SFO-specific phase path.
    const bool sfo_active = fractional_grid;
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
    // Kernels: multi-acc / fixed-38 AVX2 (see detail/cir_fir_simd.h).
    //
    std::vector<std::complex<float>>& fir_out = workspace.corr;
    const int64_t fwd = static_cast<int64_t>(tap_count) - 1;

    // Stack buffers — no heap alloc in the FIR hot path.
    // h_conj[q] = conj(values[q]) for multi-acc / AVX2.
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
    const bool bypass_filter =
        profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Bypass;
    if (bypass_filter) {
        // 1-tap strongest-path CMF: keeps phase alignment (including
        // sync_phase_gain_from_tail) consistent with single-tap sampling.
        std::fill(h_conj, h_conj + tap_count, std::complex<float>{});
        std::fill(values_nat, values_nat + tap_count, std::complex<float>{});
        h_conj[peak_idx] = std::complex<float>(1.0f, 0.0f);
        values_nat[peak_idx] = std::complex<float>(1.0f, 0.0f);
    }
    if (workspace.cached_seq.code_index != profile.frame.code_index ||
        workspace.cached_seq.sampled_pcode.empty()) {
        workspace.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    const std::vector<int8_t>& spread = workspace.cached_seq.sampled_pcode;

    // Optional sparse RAKE: choose the strongest complex CIR taps once per
    // packet. Keep indices in ascending delay order for predictable loads;
    // weights retain their estimated complex phases for coherent combining.
    alignas(32) uint8_t rake_indices[64];
    alignas(32) std::complex<float> rake_weights[64];
    const size_t rake_k = 0;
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
    if (on_demand && ((fractional_grid && !sfo_active) || rake_k > 0))
        return false;

    // Only NS-SFD still consumes a soft-chip stream on the fused PHR path.
    // Keep its -8-chip search halo, not a filtered copy of every SYNC.
    const bool skip_sync_fir = on_demand && !extending && spc_i == 2;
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
    const size_t chip_offset = extending ? workspace.softchip.chip_offset : fir_first;
    const size_t local_count = num_chips - chip_offset;
    fir_out.resize(local_count);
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
        const size_t frac_begin =
            extending ? std::min(num_chips, begin_chip)
                      : (skip_sync_fir ? fir_first : 0);
        for (size_t i = frac_begin; i < num_chips; ++i) {
            const double pd = static_cast<double>(chip_start) +
                              static_cast<double>(i) * spc;
            const int64_t p0 = static_cast<int64_t>(std::floor(pd));
            const float frac = static_cast<float>(pd - static_cast<double>(p0));
            const std::complex<float> y0 = dot_at(p0);
            const std::complex<float> y1 = dot_at(p0 + 1);
            fir_out[i - chip_offset] = y0 + frac * (y1 - y0);
        }
        checked = num_chips;
        // The fractional loop already computed the full requested range
        // [frac_begin, num_chips); skip the integer-grid main body below.
    } else if (chip_start < fwd) {
        const int64_t gap = fwd - chip_start;
        checked = std::min(num_chips,
                           static_cast<size_t>((gap + spc_i - 1) / spc_i));
    }
    if (!fractional_grid) {
        if (extending && begin_chip < checked)
            return false; // [begin_chip, checked) would never be generated
        if (extending)
            checked = std::min(num_chips, begin_chip);
    }
    // Edge chips: FIR window may clip below sample 0 (bounds-checked scalar).
    // A prefix call handles them once; an extension starts after them.
    for (size_t i = extending ? checked : 0;
         !fractional_grid && !skip_sync_fir && i < checked; ++i) {
        const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
        fir_out[i - chip_offset] = clipped_chip(p);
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
                fir_out[i - chip_offset] = rx0[idx];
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
                            fir_out.data() + (i - chip_offset));
                    else
                        cir_fir::dot_topk_x4_avx2<8>(
                            rx0 + win, rake_indices, rake_weights,
                            fir_out.data() + (i - chip_offset));
                }
            }
#endif
            for (; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i - chip_offset] = cir_fir::dot_topk(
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
                                                 fir_out.data() + (i - chip_offset));
                }
            }
            for (; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i - chip_offset] =
                    cir_fir::dot_avx2_fixed38(rx0 + win, h_conj, tap_count);
            }
        } else {
            for (size_t i = checked; i < num_chips; ++i) {
                const int64_t p = chip_start + static_cast<int64_t>(i) * spc_i;
                const size_t win = static_cast<size_t>(p - fwd);
                fir_out[i - chip_offset] =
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
        rot = workspace.softchip.rot;
    } else if (skip_sync_fir && !sfo_active) {
        const auto phase_begin = std::chrono::steady_clock::now();
        std::complex<float> gain{};
        bool gain_ok = false;
        // The fused CIR estimator already produced the coherent tail average
        // (last 32 SYNCs, CFO-compensated) from the raw frame.  Contract it
        // with the CIR taps instead of re-reading 32 x 1052 derotated samples.
        if (workspace.cir_avg_tail_valid &&
            workspace.cir_avg_tail.size() >= 2 * (spread.size() - 1) + tap_count) {
            gain_ok = sync_phase_gain_from_tail(
                workspace.cir_avg_tail.data(), h_conj, tap_count, spread, gain);
        }
        if (!gain_ok) {
            gain_ok = sync_phase_gain(
                rx, n,
                chip_start - fwd + static_cast<int64_t>(2 * phase_first),
                h_conj, tap_count, spread, phase_reps, workspace.work, gain);
        }
        if (!gain_ok)
            return false;
        const float ang = std::arg(gain);
        rot = std::complex<float>(std::cos(-ang), std::sin(-ang));
        workspace.softchip.rot = rot;
        out.sync_phase_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - phase_begin).count());
    } else {
        if (phase_first < chip_offset)
            return false;
        std::complex<float> gain(0.0f, 0.0f);
        size_t s = 0;
        for (size_t i = 0; i < phase_len; ++i) {
            gain += static_cast<float>(spread[s]) *
                    fir_out[phase_first + i - chip_offset];
            if (++s == openuwb::hrp::kHrpChipsPerSymbol)
                s = 0;
        }
        const float ang = std::arg(gain);
        rot = std::complex<float>(std::cos(-ang), std::sin(-ang));
        if (on_demand)
            workspace.softchip.rot = rot;
    }

    // Merged postprocess: compute only the rotated real component and track
    // max|real|, then normalize into soft_chips. No later stage consumes the
    // rotated complex corr stream, so writing it back wastes ~1.2 MB/packet.
    workspace.soft_chips.resize(local_count);
    if (!extending) {
        // Every stored chip is part of the computed window.
        const float mx = project_soft_chips(
            fir_out.data(), workspace.soft_chips.data(), local_count, rot);
        const float inv_denom = 1.0f / (mx + 1e-12f);
        for (float& chip : workspace.soft_chips)
            chip *= inv_denom;
        if (on_demand) {
            workspace.softchip.chip_offset = chip_offset;
            workspace.softchip.prefix_max = mx;
            workspace.softchip.generated = num_chips;
            workspace.softchip.prepared = true;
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
        const size_t local_begin = begin_chip - chip_offset;
        const float ext_mx = project_soft_chips(
            fir_out.data() + local_begin, workspace.soft_chips.data() + local_begin,
            local_count - local_begin, rot);
        const float final_max = std::max(workspace.softchip.prefix_max, ext_mx);
        rescale_prefix(workspace.soft_chips, local_begin,
                              workspace.softchip.prefix_max, final_max);
        const float inv_denom = 1.0f / (final_max + 1e-12f);
        for (size_t i = local_begin; i < local_count; ++i)
            workspace.soft_chips[i] *= inv_denom;
        workspace.softchip.prefix_max = final_max;
        workspace.softchip.generated = num_chips;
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

bool estimate_cir_and_softchips(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const std::vector<int8_t>& preamble_code,
                         CirResult& out,
                         DemodWorkspace& workspace,
                         size_t max_chips,
                         size_t begin_chip)
{
    if (!estimate_cir(rx, n, profile, timing, preamble_code, out, workspace))
        return false;
    return filter_softchips_from_cir(rx, n, profile, timing, out, workspace,
                                    max_chips, begin_chip);
}

} // namespace openuwb::hrp::rx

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
        phr_start + static_cast<int64_t>(kPhrSymbols) *
                        static_cast<int64_t>(kPhrChipsPerSymbol);
    if (phr_start < 0 || payload_start < 0)
        return false;
    const int64_t payload_end =
        payload_start + static_cast<int64_t>(payload_symbols) *
                            static_cast<int64_t>(kChipsPerSymbol);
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
