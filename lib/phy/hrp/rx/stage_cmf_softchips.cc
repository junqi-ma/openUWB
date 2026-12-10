// SPDX-License-Identifier: GPL-3.0-or-later


// Implementations for the RX soft-chip, PHR, payload and fused-CMF stages.
// The headers keep only declarations; see include/openuwb/phy/hrp/rx/.
#include "internal/stage_cir_cmf.h"
#include "internal/stage_decode.h"
#include "internal/execution_plan.h"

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
namespace openuwb::hrp::rx {
bool stage_softchips_from_cir(const std::complex<float>* rx,
                              size_t n,
                              const openuwb::hrp::rx::DemodConfig& profile,
                              const TimingResult& timing,
                              CirResult& out,
                              DemodScratch& scratch,
                              size_t max_chips,
                              size_t begin_chip)
{
    const bool on_demand = max_chips != 0;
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
    // On-demand uses a separate output buffer: the prefix must survive the
    // extension call's CIR re-estimate (which temporarily uses scratch.corr).
    std::vector<std::complex<float>>& fir_out =
        on_demand ? scratch.softchip_corr : scratch.corr;
    fir_out.resize(num_chips);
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
            fir_out[i] = y0 + frac * (y1 - y0);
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

bool correlate_bpm_known_hop_fused_cfo(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    double samples_per_chip_actual,
    const BpmFieldSpec& spec,
    const int8_t* pn,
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
    if (spec.symbols == 0 || spec.symbols > (static_cast<size_t>(1) << 20))
        return false;
    if (spec.chips_per_burst == 0 || spec.chips_per_symbol == 0 ||
        (spec.chips_per_symbol % 2) != 0)
        return false;
    if (chip_start < 0 || spec.field_start_chip < 0)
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

    const size_t symbols = spec.symbols;
    const size_t cpb = spec.chips_per_burst;
    const size_t cps = spec.chips_per_symbol;
    const size_t half_cps = cps / 2;
    const int64_t field_start = spec.field_start_chip;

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
    if (!pn_stream_is_pm1(pn, symbols * cpb))
        return false;

    const size_t len = template_length(tap_count, kSamplesPerChip, cpb);
    const double w = cfo_w_rad;
    const bool has_cfo = (w != 0.0);
    const bool fast = (cpb == kChipsPerBurst && tap_count == kFusedFastTaps);
    const bool sfo_path = sfo;
    const double spc_d =
        sfo_path ? samples_per_chip_actual
                 : static_cast<double>(kSamplesPerChip);
    const size_t bins = sfo_path ? frac_phase_bins : 0;

    int64_t base0 = 0;
    double base_d = 0.0;
    const int64_t spc_i = static_cast<int64_t>(kSamplesPerChip);
    const int64_t hop_i = static_cast<int64_t>(cpb) * spc_i;
    const int64_t half_i = static_cast<int64_t>(half_cps) * spc_i;
    const int64_t stride_i = static_cast<int64_t>(cps) * spc_i;
    const double stride_d = static_cast<double>(cps) * spc_d;

    if (!sfo_path) {
        if (field_start >
            (std::numeric_limits<int64_t>::max() - chip_start) / spc_i)
            return false;
        const int64_t window0 = chip_start + field_start * spc_i;
        base0 = window0 - static_cast<int64_t>(tap_count) + 1;
        if (base0 < 0)
            return false;
        // Furthest window: known hop 1, BPM half 1.
        const int64_t max_off = hop_i + half_i;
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
                 static_cast<double>(field_start) * spc_d -
                 static_cast<double>(tap_count) + 1.0;
        if (base_d < 0.0 || !std::isfinite(base_d))
            return false;
        const double last_d =
            base_d + static_cast<double>(symbols - 1) * stride_d +
            static_cast<double>(cpb + half_cps) * spc_d;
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

    scratch.ensure_known_hop(tap_count, cpb);
    if (sfo_path)
        scratch.ensure_known_hop_sfo(tap_count, bins, cpb);

    using clock = std::chrono::steady_clock;
    clock::time_point t_begin{};
    clock::time_point t_templ{};
    if (timings)
        t_begin = clock::now();

    std::complex<float>* chip_phase = scratch.kh_chip_phase.data();
    std::complex<float>* tpl = scratch.fused_tpl.data();
    if (!sfo_path) {
        build_fused_tap_ramp(scratch.fused_h_w.data(), fir_taps, tap_count, w,
                             chip_phase, cpb);
        if (fast) {
            build_fused_half_lut(scratch.fused_lut_lo.data(),
                                 scratch.fused_lut_hi.data(),
                                 scratch.fused_h_w.data(), chip_phase);
        }
    } else {
        for (size_t b = 0; b < bins; ++b) {
            build_fused_tap_ramp(scratch.kh_h_w.data() + b * tap_count,
                                 frac_cir_bank + b * tap_count, tap_count, w,
                                 chip_phase, cpb);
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

    // Per-packet constants.
    std::complex<float> hop_phase[2] = {
        std::complex<float>(1.0f, 0.0f), std::complex<float>(1.0f, 0.0f)
    };
    std::complex<float> half_phase(1.0f, 0.0f);
    if (!sfo_path && has_cfo) {
        hop_phase[1] = std::complex<float>(
            static_cast<float>(std::cos(-w * static_cast<double>(hop_i))),
            static_cast<float>(std::sin(-w * static_cast<double>(hop_i))));
        half_phase = std::complex<float>(
            static_cast<float>(std::cos(-w * static_cast<double>(half_i))),
            static_cast<float>(std::sin(-w * static_cast<double>(half_i))));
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
            const double dh =
                -w * static_cast<double>(half_i + idx - 1);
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
        const int8_t* ps = pn + s * cpb;
        const int hop = (ps[0] < 0) ? 1 : 0;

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
                // Anchor at win0 + hop*hop_i, i.e. the true half-0 window.
                phase0 = std::complex<float>(static_cast<float>(ramp.real()),
                                             static_cast<float>(ramp.imag())) *
                         hop_phase[hop];
                phase1 = phase0 * half_phase;
                ramp *= ramp_step;
            }
            win0 = base0 + static_cast<int64_t>(s) * stride_i +
                   static_cast<int64_t>(hop) * hop_i;
            win1 = win0 + half_i;
        } else {
            // Half 0 starts at the known-hop offset (hop*cpb chips); half 1 is
            // half_cps chips later.
            const double pos0 =
                base_d + static_cast<double>(s) * stride_d +
                static_cast<double>(hop * cpb) * spc_d;
            int64_t int0 = 0;
            int64_t int1 = 0;
            size_t bin0 = 0;
            size_t bin1 = 0;
            if (!decompose_frac_position(pos0, bins, int0, bin0))
                return false;
            if (!decompose_frac_position(
                    pos0 + static_cast<double>(half_cps) * spc_d,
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
                if (d1 >= half_i - 1 && d1 <= half_i + 1) {
                    const std::complex<double> p1 =
                        ramp * sfo_half_lut[d1 - (half_i - 1)];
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
            for (size_t c = 0; c < cpb; ++c) {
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
            dot2_shared_generic(rx_raw + win0, rx_raw + win1, tpl, len, m);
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
    return correlate_bpm_known_hop_fused_cfo(
        rx_raw, n, fir_taps, tap_count, chip_start, samples_per_chip_actual,
        BpmFieldSpec::Payload(payload_start, symbols), pn, polarity, rot,
        cfo_w_rad, pll_cfg, out, scratch, timings, write_complex,
        frac_cir_bank, frac_phase_bins);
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
