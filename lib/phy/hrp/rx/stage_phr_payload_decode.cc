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


namespace openuwb::hrp::rx {
bool stage_ns_sfd(const std::vector<float>& soft_chips,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const std::vector<int8_t>& sfd_sequence,
                  size_t chips_per_symbol,
                  NsSfdResult& out,
                  DemodScratch& scratch)
{
    out = NsSfdResult{};
    if (soft_chips.empty() || sfd_sequence.empty() || chips_per_symbol == 0)
        return false;

    // spread = kron(sfd_sequence, spread_code); both real ternary -> real.
    const char* cur_mode = profile.frame.sfd_mode.c_str();
    if (scratch.cached_seq.code_index != profile.frame.code_index ||
        scratch.cached_seq.sfd_mode != cur_mode ||
        scratch.cached_seq.sampled_pcode.empty()) {
        scratch.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    if (scratch.cached_seq.sfd_seq != sfd_sequence ||
        scratch.cached_seq.ns_sfd_sparse.empty()) {
        scratch.cached_seq.sfd_seq = sfd_sequence;
        scratch.cached_seq.ns_sfd_sparse.clear();
        const std::vector<int8_t>& sc = scratch.cached_seq.sampled_pcode;
        scratch.cached_seq.ns_sfd_total_chips = sfd_sequence.size() * sc.size();
        for (size_t i = 0; i < sfd_sequence.size(); ++i) {
            const int8_t si = sfd_sequence[i];
            if (si == 0) continue;
            for (size_t j = 0; j < sc.size(); ++j) {
                const int8_t pj = sc[j];
                if (pj == 0) continue;
                const int8_t val = static_cast<int8_t>(si * pj);
                scratch.cached_seq.ns_sfd_sparse.push_back({ static_cast<uint32_t>(i * sc.size() + j), val });
            }
        }
        scratch.cached_seq.ns_sfd_norm = std::sqrt(static_cast<float>(scratch.cached_seq.ns_sfd_sparse.size()));
    }

    const size_t sfd_len = sfd_sequence.size() * chips_per_symbol;
    const int64_t expected =
        static_cast<int64_t>(profile.frame.sync_repetitions) *
        static_cast<int64_t>(chips_per_symbol);
    const int64_t half = 8;
    const int64_t lo = std::max<int64_t>(0, expected - half);
    const int64_t hi = std::min<int64_t>(
        static_cast<int64_t>(soft_chips.size()) - static_cast<int64_t>(sfd_len),
        expected + half);
    if (hi < lo)
        return false;

    const size_t lag_count = static_cast<size_t>(hi - lo + 1);
    std::array<float, 2 * half + 1> lag_powers{};
    float best = -1.0f;
    size_t best_idx = 0;
    int64_t best_k = lo;
    int pol = 1;

    if (chips_per_symbol == scratch.cached_seq.sampled_pcode.size() &&
        scratch.cached_seq.ns_sfd_total_chips == sfd_len &&
        !scratch.cached_seq.ns_sfd_sparse.empty()) {
        const float spread_norm = scratch.cached_seq.ns_sfd_norm;
        double win_energy = 0.0;
        for (size_t i = 0; i < sfd_len; ++i) {
            const double v = static_cast<double>(
                soft_chips[static_cast<size_t>(lo + static_cast<int64_t>(i))]);
            win_energy += v * v;
        }
        if (!std::isfinite(win_energy) || win_energy < 0.0)
            return false;

        for (int64_t k = lo; k <= hi; ++k) {
            if (k > lo) {
                const double v_in = static_cast<double>(
                    soft_chips[static_cast<size_t>(k + static_cast<int64_t>(sfd_len) - 1)]);
                const double v_out = static_cast<double>(
                    soft_chips[static_cast<size_t>(k - 1)]);
                win_energy += v_in * v_in - v_out * v_out;
                if (!std::isfinite(win_energy))
                    return false;
            }
            const float seg_norm = std::sqrt(std::max(0.0, win_energy));
            float corr = 0.0f;
            for (const auto& entry : scratch.cached_seq.ns_sfd_sparse) {
                const float v = soft_chips[static_cast<size_t>(k + static_cast<int64_t>(entry.offset))];
                // The sparse sign pattern is fixed across the 17 lag trials, so
                // the branch predictor learns it; add/sub is cheaper than the
                // branchless `sign * v` multiply.
                if (entry.sign > 0)
                    corr += v;
                else
                    corr -= v;
            }
            const float m = std::abs(corr) / (spread_norm * seg_norm + 1e-12f);
            const size_t lag_idx = static_cast<size_t>(k - lo);
            lag_powers[lag_idx] = m * m;
            if (m > best) {
                best = m;
                best_idx = lag_idx;
                best_k = k;
                pol = (corr >= 0.0f) ? 1 : -1;
            }
        }
    } else {
        const std::vector<int8_t>& spread_code = scratch.cached_seq.sampled_pcode;
        scratch.work.assign(sfd_len, std::complex<float>(0.0f, 0.0f));
        for (size_t i = 0; i < sfd_sequence.size(); ++i)
            for (size_t j = 0; j < spread_code.size(); ++j)
                scratch.work[i * spread_code.size() + j] = std::complex<float>(
                    static_cast<float>(sfd_sequence[i] * spread_code[j]), 0.0f);
        float spread_norm = 0.0f;
        for (size_t i = 0; i < sfd_len; ++i)
            spread_norm += std::norm(scratch.work[i]);
        spread_norm = std::sqrt(spread_norm);

        for (int64_t k = lo; k <= hi; ++k) {
            float seg_norm = 0.0f, corr = 0.0f;
            for (size_t i = 0; i < sfd_len; ++i) {
                const float v = soft_chips[static_cast<size_t>(k + (int64_t)i)];
                seg_norm += v * v;
                corr += scratch.work[i].real() * v;
            }
            seg_norm = std::sqrt(seg_norm);
            const float m = std::abs(corr) / (spread_norm * seg_norm + 1e-12f);
            const size_t lag_idx = static_cast<size_t>(k - lo);
            lag_powers[lag_idx] = m * m;
            if (m > best) {
                best = m;
                best_idx = lag_idx;
                best_k = k;
                pol = (corr >= 0.0f) ? 1 : -1;
            }
        }
    }

    const MatchedFilterPeak peak{best_idx, lag_powers[best_idx], {}};
    if (!raw_lag_par_passes(lag_powers.data(), lag_count, peak,
                                   kNsSfdParGuard, kNsSfdParMinBackground,
                                   kNsSfdParFloor))
        return false;

    out.ok = true;
    out.sfd_start_chip = best_k;
    out.sfd_end_chip = best_k + static_cast<int64_t>(sfd_len) - 1;
    out.polarity = pol;
    out.metric = best;
    return true;
}

} // namespace openuwb::hrp::rx

namespace openuwb::hrp::rx {
bool prepare_fused_phr_pn(DemodScratch& scratch, size_t code_index)
{
    const size_t nbits =
        rxfusion::kPhrSymbols * rxfusion::kPhrChipsPerBurst;
    if (scratch.fused_phr.code_index == code_index &&
        scratch.fused_phr.pn.size() == nbits)
        return true;
    if (!detail::bprf_spreading(scratch.fused_phr.pn, code_index,
                                rxfusion::kPhrScramOffset, nbits)) {
        scratch.fused_phr.code_index = 0;
        scratch.fused_phr.pn.clear();
        scratch.fused_phr.reset_decisions();
        return false;
    }
    scratch.fused_phr.code_index = code_index;
    scratch.fused_phr.reset_decisions();
    return true;
}

bool stage_phr_fused_cmf(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const CirResult& cir,
                         const std::vector<float>& prefix_soft_chips,
                         const NsSfdResult& ns_sfd,
                         PhrResult& out,
                         DemodScratch& scratch,
                         uint64_t& template_us,
                         uint64_t& correlate_us,
                         uint64_t& decode_us,
                         uint64_t& decode_ns,
                         size_t& symbols_out,
                         double cfo_w_rad)
{
    out = PhrResult{};
    template_us = 0;
    correlate_us = 0;
    decode_us = 0;
    decode_ns = 0;
    symbols_out = 0;
    if (!rx || !ns_sfd.ok || ns_sfd.sfd_end_chip < 0)
        return false;
    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    if (phr_start < 0 ||
        static_cast<size_t>(phr_start) > prefix_soft_chips.size())
        return false;

    const size_t tap_count = cir.cir_filter_taps.size();
    if (tap_count == 0 || tap_count > rxfusion::kMaxTapCount)
        return false;
    if (tap_count != profile.cir.pre_samples + profile.cir.post_samples)
        return false;
    // The fused SFO tracker admits both integer and fractional chip grids.
    // Bypass is a 1-tap strongest-path CMF specialization.
    std::complex<float> bypass_taps[rxfusion::kMaxTapCount];
    const std::complex<float>* taps = cir.cir_filter_taps.data();
    if (profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Bypass) {
        std::fill(bypass_taps, bypass_taps + tap_count, std::complex<float>{});
        const size_t peak = (cir.peak_tap < tap_count) ? cir.peak_tap : 0;
        bypass_taps[peak] = std::complex<float>(1.0f, 0.0f);
        taps = bypass_taps;
    }
    const bool sfo_track =
        !integer_chip_grid_at(cir.samples_per_chip,
                              rxfusion::kSamplesPerChip,
                              kIntegerGridCeilingPpm * 1e-6);
    if (profile.cir.pre_samples > tap_count)
        return false;
    if (!scratch.softchip.prepared || !std::isfinite(scratch.softchip.rot.real()) ||
        !std::isfinite(scratch.softchip.rot.imag()))
        return false;

    const int64_t chip_start =
        timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0 || static_cast<int64_t>(n) <= chip_start)
        return false;

    const auto t_plan0 = std::chrono::steady_clock::now();
    if (!prepare_fused_phr_pn(scratch, profile.frame.code_index))
        return false;
    const auto t_plan1 = std::chrono::steady_clock::now();
    const uint64_t plan_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(t_plan1 - t_plan0)
            .count());

    const std::complex<float>* bank = nullptr;
    size_t bins = 0;
    if (sfo_track) {
        bins = kSfoPhaseBins;
        scratch.frac_cir_bank.resize(bins * tap_count);
        if (!build_fractional_cir_bank(
                taps, tap_count, bins, scratch.frac_cir_bank.data()))
            return false;
        bank = scratch.frac_cir_bank.data();
    }

    const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;
    rxfusion::Timings timings;
    rxfusion::Metrics2& pm = scratch.fused_phr.metrics2;
    const rxfusion::DdPllConfig pll{};
    // Known-hop 2-candidate PHR on raw IQ with fused CFO + optional SFO bank.
    if (!rxfusion::correlate_bpm_known_hop_fused_cfo(
            rx, n, taps, tap_count, chip_start,
            sfo_track ? cir.samples_per_chip
                      : static_cast<double>(rxfusion::kSamplesPerChip),
            rxfusion::BpmFieldSpec::Phr(phr_start),
            scratch.fused_phr.pn.data(), pol, scratch.softchip.rot,
            cfo_w_rad, pll, pm, scratch.fused_phr.kernel, &timings,
            /*write_complex=*/true, bank, bins))
        return false;
    scratch.fused_phr.metrics2_valid = true;
    template_us = plan_us + timings.template_update_us;
    correlate_us = timings.correlate_us;

    // Decisions and LLRs from the two known-hop metrics.
    auto& pg0 = scratch.fused_phr.g0;
    auto& pg1 = scratch.fused_phr.g1;
    auto& pll0 = scratch.fused_phr.llr0;
    auto& pll1 = scratch.fused_phr.llr1;
    pg0.resize(rxfusion::kPhrSymbols);
    pg1.resize(rxfusion::kPhrSymbols);
    pll0.resize(rxfusion::kPhrSymbols);
    pll1.resize(rxfusion::kPhrSymbols);
    for (size_t s = 0; s < rxfusion::kPhrSymbols; ++s) {
        const float a = pm.m0[s];
        const float b = pm.m1[s];
        pg0[s] = (std::abs(a) >= std::abs(b)) ? 0 : 1;
        const float best = (pg0[s] == 0) ? a : b;
        pg1[s] = (best < 0.0f) ? 1 : 0;
        pll0[s] = std::abs(a) - std::abs(b);
        pll1[s] = std::max(a, b) - std::max(-a, -b);
    }

    const auto t_decode0 = std::chrono::steady_clock::now();
    const bool decoded = detail::decode_phr_biorth_soft(
        pm.m0.data(), pm.m1.data(), prefix_soft_chips, ns_sfd, out);

    // Only publish the cache once the decode succeeded: a failed PHR must not
    // leave decisions/LLRs that a later stage could mistake for this packet's.
    scratch.fused_phr.decisions_valid = decoded;
    decode_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - t_decode0)
            .count());
    decode_us = decode_ns / 1000;
    symbols_out = rxfusion::kPhrSymbols;
    if (!decoded) {
        scratch.fused_phr.reset_decisions();
        return false;
    }
    return true;
}

} // namespace openuwb::hrp::rx

// ---- demod_payload.h ----

namespace openuwb::hrp::rx {
bool prepare_fused_payload_pn(DemodScratch& scratch,
                              size_t code_index,
                              size_t symbols)
{
    const size_t nbits = symbols * rxfusion::kChipsPerBurst;
    if (scratch.fused.code_index == code_index &&
        scratch.fused.symbols == symbols &&
        scratch.fused.pn.size() == nbits)
        return true;
    if (!detail::bprf_spreading(scratch.fused.pn, code_index, 1344, nbits)) {
        scratch.fused.code_index = 0;
        scratch.fused.symbols = 0;
        scratch.fused.pn.clear();
        return false;
    }
    scratch.fused.code_index = code_index;
    scratch.fused.symbols = symbols;
    return true;
}

bool stage_payload_fused_cmf(const std::complex<float>* rx,
                             size_t n,
                             const openuwb::hrp::rx::DemodConfig& profile,
                             const TimingResult& timing,
                             const CirResult& cir,
                             const std::vector<float>& prefix_soft_chips,
                             const NsSfdResult& ns_sfd,
                             const PhrResult& phr,
                             PayloadResult& out,
                             DemodScratch& scratch,
                             uint64_t& template_us,
                             uint64_t& correlate_us,
                             uint64_t& decode_us,
                             uint64_t& decode_ns,
                             size_t& symbols_out,
                             const std::vector<int8_t>* phr_g0,
                             const std::vector<int8_t>* phr_g1,
                             PayloadSubTimers* sub,
                             const std::vector<float>* phr_llr0,
                             const std::vector<float>* phr_llr1,
                             double cfo_w_rad)
{
    // Diagnostic child timing of `stage_payload_us`; see stage_payload_fcs().
    detail::PayloadSubTimer sub_guard(sub);
    if (sub)
        ++sub->fused_calls;
    out = PayloadResult{};
    template_us = 0;
    correlate_us = 0;
    decode_us = 0;
    decode_ns = 0;
    symbols_out = 0;
    if (!rx || !phr.ok || !ns_sfd.ok || phr.psdu_length == 0 ||
        phr.psdu_length > profile.frame.max_psdu_bytes)
        return false;

    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    const int64_t payload_start =
        phr_start + static_cast<int64_t>(kPhrSymbols) *
                       static_cast<int64_t>(kPhrChipsPerSymbol);
    if (phr_start < 0 || payload_start < 0)
        return false;
    // When the fused PHR stage supplies the raw 21 g0/g1 decisions, the
    // payload path does not need the PHR soft chips in the prefix.  Otherwise
    // it must reproduce the legacy bprf_demod() admission exactly.
    const bool have_phr_decisions = phr_g0 && phr_g1;
    if (!have_phr_decisions &&
        static_cast<size_t>(phr_start) +
                kPhrSymbols * kPhrChipsPerSymbol >
            prefix_soft_chips.size())
        return false;

    const size_t psdu_bits = static_cast<size_t>(phr.psdu_length) * 8;
    const size_t num_blocks = (psdu_bits + 329) / 330;
    const size_t symbols = psdu_bits + 48 * num_blocks;
    if (symbols == 0)
        return false;
    symbols_out = symbols;

    const size_t tap_count = cir.cir_filter_taps.size();
    if (tap_count == 0 || tap_count > rxfusion::kMaxTapCount)
        return false;
    if (tap_count != profile.cir.pre_samples + profile.cir.post_samples)
        return false;
    // Every fused kernel below reads the estimated taps with the unchanged
    // `tap_count` (so the fixed 38-tap fast path is still selected).
    // Bypass is a 1-tap strongest-path CMF specialization.
    std::complex<float> bypass_taps[rxfusion::kMaxTapCount];
    const std::complex<float>* taps = cir.cir_filter_taps.data();
    if (profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Bypass) {
        std::fill(bypass_taps, bypass_taps + tap_count, std::complex<float>{});
        const size_t peak = (cir.peak_tap < tap_count) ? cir.peak_tap : 0;
        bypass_taps[peak] = std::complex<float>(1.0f, 0.0f);
        taps = bypass_taps;
    }
    const bool sfo_track =
        !integer_chip_grid_at(cir.samples_per_chip,
                              rxfusion::kSamplesPerChip,
                              kIntegerGridCeilingPpm * 1e-6);
    if (profile.cir.pre_samples > tap_count)
        return false;
    if (!scratch.softchip.prepared || std::norm(scratch.softchip.rot) <= 0.0f ||
        !std::isfinite(scratch.softchip.rot.real()) ||
        !std::isfinite(scratch.softchip.rot.imag()))
        return false;

    const int64_t chip_start =
        timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0 || static_cast<int64_t>(n) <= chip_start)
        return false;
    const int64_t max_chip =
        (static_cast<int64_t>(n) - 1 - chip_start) /
        static_cast<int64_t>(rxfusion::kSamplesPerChip);
    if (max_chip < 0)
        return false;

    // Reproduce the exact length of the soft-chip stream that the legacy
    // on-demand path would have produced (prefix + optional extension).  The
    // legacy bprf_demod() admission is `payload_start + 64*nsym <= stream`,
    // which is 16 chips stricter than the last actually used chip.  Using only
    // the raw-IQ length here would be a different contract if the chip budget
    // ever became the limiting factor.
    const size_t prefix_chips = cir.soft_chip_count;
    size_t stream_chips = prefix_chips;
    const size_t final_budget = final_chip_budget(
        profile, ns_sfd.sfd_end_chip, phr.psdu_length);
    if (final_budget > prefix_chips) {
        const double spc = cir.samples_per_chip;
        const int64_t last_by_budget =
            chip_start + static_cast<int64_t>(std::ceil(
                             static_cast<double>(final_budget - 1) * spc));
        const int64_t last_chip_sample =
            std::min<int64_t>(static_cast<int64_t>(n), last_by_budget);
        const int64_t last_pos = last_chip_sample - 1;
        if (last_pos < chip_start)
            return false;
        stream_chips = static_cast<size_t>(
                           std::floor(static_cast<double>(last_pos - chip_start) /
                                      spc)) +
                       1;
    }
    if (payload_start + static_cast<int64_t>(symbols) *
                            static_cast<int64_t>(kPayloadChipsPerSymbol) >
        static_cast<int64_t>(stream_chips))
        return false;

    const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;
    const std::complex<float> rot = scratch.softchip.rot;
    const double cfo_eff = cfo_w_rad;
    rxfusion::Timings timings;
    {
        // PN build + known-hop 2-candidate correlation is the fused "soft bit"
        // generation; it is the soft bucket of this path.
        detail::PayloadSubBucket soft_bucket(sub, &PayloadSubTimers::soft_us);
        const auto t_plan0 = std::chrono::steady_clock::now();
        if (!prepare_fused_payload_pn(scratch, profile.frame.code_index, symbols))
            return false;
        const auto t_plan1 = std::chrono::steady_clock::now();
        const uint64_t plan_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_plan1 -
                                                                  t_plan0)
                .count());

        if (sub)
            ++sub->fused_metric_passes;
        const std::complex<float>* bank = nullptr;
        size_t bins = 0;
        if (sfo_track) {
            bins = kSfoPhaseBins;
            scratch.frac_cir_bank.resize(bins * tap_count);
            if (!build_fractional_cir_bank(
                    taps, tap_count, bins,
                    scratch.frac_cir_bank.data()))
                return false;
            bank = scratch.frac_cir_bank.data();
        }
        const rxfusion::DdPllConfig pll{};
        if (!rxfusion::correlate_bpm_known_hop_fused_cfo(
                rx, n, taps, tap_count, chip_start,
                sfo_track
                    ? cir.samples_per_chip
                    : static_cast<double>(rxfusion::kSamplesPerChip),
                rxfusion::BpmFieldSpec::Payload(payload_start, symbols),
                scratch.fused.pn.data(), pol, rot,
                cfo_eff, pll, scratch.fused.metrics2,
                scratch.fused.kernel, &timings, /*write_complex=*/false,
                bank, bins))
            return false;
        scratch.fused.metrics2_valid = true;
        for (float v : scratch.fused.metrics2.m0)
            if (!std::isfinite(v))
                return false;
        for (float v : scratch.fused.metrics2.m1)
            if (!std::isfinite(v))
                return false;
        template_us = plan_us + timings.template_update_us;
        correlate_us = timings.correlate_us;
    }

    const auto t_decode0 = std::chrono::steady_clock::now();
    auto stamp_decode = [&]() {
        decode_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - t_decode0)
                .count());
        decode_us = decode_ns / 1000;
    };
    std::vector<int8_t>& g0 = scratch.fused.g0;
    std::vector<int8_t>& g1 = scratch.fused.g1;
    const std::vector<int8_t>* g0p = phr_g0;
    const std::vector<int8_t>* g1p = phr_g1;
    {
        detail::PayloadSubBucket soft_bucket(sub, &PayloadSubTimers::soft_us);
        if (!g0p || !g1p || g0p->size() != 21 || g1p->size() != 21) {
            stamp_decode();
            return false;
        }
        const auto& a = scratch.fused.metrics2.m0;
        const auto& b = scratch.fused.metrics2.m1;
        g0.resize(symbols);
        g1.resize(symbols);
        for (size_t s = 0; s < symbols; ++s) {
            g0[s] = (std::abs(a[s]) >= std::abs(b[s])) ? 0 : 1;
            const float best = (g0[s] == 0) ? a[s] : b[s];
            g1[s] = (best < 0.0f) ? 1 : 0;
        }
    }

    // Attempt 1 — hard-decision fast path.  On success this is the whole cost
    // of a high-SNR packet: nothing below runs.  If RS succeeds without a valid
    // FCS (e.g. non-FCS diagnostic payloads), preserve it as a fallback payload
    // while soft retries attempt to find a valid-FCS codeword.
    PayloadResult best_rs_out;
    bool have_rs_out = false;
    const bool decoded = detail::decode_payload_hard(
        *g0p, *g1p, g0, g1, psdu_bits, out, sub, &scratch.fused.decode);
    if (decoded && out.fcs_pass) {
        stamp_decode();
        return true;
    }
    if (decoded && out.ok) {
        best_rs_out = out;
        have_rs_out = true;
    }

    // Attempt 2 (M4) — joint bi-orthogonal ML Viterbi (terminated tail) on the
    // same known-hop metrics.
    if (scratch.fused_phr.metrics2_valid &&
        scratch.fused_phr.metrics2.m0.size() == 21) {
        const float* bm0 = scratch.fused.metrics2.m0.data();
        const float* bm1 = scratch.fused.metrics2.m1.data();
        PayloadResult ml_out;
        const bool ml_decoded = detail::decode_payload_biorth_soft(
            scratch.fused_phr.metrics2.m0.data(),
            scratch.fused_phr.metrics2.m1.data(), bm0, bm1, symbols,
            psdu_bits, ml_out, sub, &scratch.fused.decode, /*terminated=*/true,
            /*enable_clip=*/true);
        if (ml_decoded && ml_out.fcs_pass) {
            out = std::move(ml_out);
            stamp_decode();
            return true;
        }
        if (ml_decoded && ml_out.ok && !have_rs_out) {
            best_rs_out = std::move(ml_out);
            have_rs_out = true;
        }

        // Attempt 2b — failure-path-only `-pol` retry: negate the metrics
        // without re-running correlation.
        auto& v0 = scratch.fused.biorth_m0;
        auto& v1 = scratch.fused.biorth_m1;
        v0.resize(symbols);
        v1.resize(symbols);
        const auto& ma = scratch.fused.metrics2.m0;
        const auto& mb = scratch.fused.metrics2.m1;
        for (size_t s = 0; s < symbols; ++s) {
            v0[s] = -ma[s];
            v1[s] = -mb[s];
        }
        float np0[rxfusion::kPhrSymbols];
        float np1[rxfusion::kPhrSymbols];
        for (size_t s = 0; s < rxfusion::kPhrSymbols; ++s) {
            np0[s] = -scratch.fused_phr.metrics2.m0[s];
            np1[s] = -scratch.fused_phr.metrics2.m1[s];
        }
        PayloadResult pol_out;
        const bool pol_decoded = detail::decode_payload_biorth_soft(
            np0, np1, v0.data(), v1.data(), symbols, psdu_bits, pol_out, sub,
            &scratch.fused.decode, /*terminated=*/true, /*enable_clip=*/true);
        if (pol_decoded && pol_out.fcs_pass) {
            out = std::move(pol_out);
            stamp_decode();
            return true;
        }
    }

    if (have_rs_out)
        out = std::move(best_rs_out);
    (void)phr_llr0;
    (void)phr_llr1;
    stamp_decode();
    return false;
}

} // namespace openuwb::hrp::rx

// ---- rx_fused_cmf.h ----

