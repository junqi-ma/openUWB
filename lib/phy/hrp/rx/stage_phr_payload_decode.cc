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

namespace openuwb::hrp::rx::detail {
bool phr_secded_parse(const std::vector<int8_t>& decoded,
                      const std::vector<float>& soft_chips,
                      const NsSfdResult& ns_sfd,
                      PhrResult& out)
{
    out = PhrResult{};
    if (decoded.size() < 19)
        return false;

    std::vector<int8_t> sys13(decoded.begin(), decoded.begin() + 13);
    std::vector<int8_t> recv_par(decoded.begin() + 13, decoded.begin() + 19);
    std::vector<int8_t> phr19;
    detail::hrp_secded(sys13, phr19);
    int8_t synd[6];
    for (int i = 0; i < 6; ++i)
        synd[i] = static_cast<int8_t>(recv_par[i] ^ phr19[13 + i]);

    bool secded_pass = true;
    int idx = 0;
    for (int i = 1; i < 6; ++i)
        idx |= (synd[i] << (i - 1));
    if (idx > 0) {
        if (!synd[0]) {
            secded_pass = false; // DED: uncorrectable double-bit error; do not flip
        } else {
            static const int kAddresses[13] = { 3, 5, 6, 7, 9, 10, 11,
                                                12, 13, 14, 15, 17, 18 };
            for (int j = 0; j < 13; ++j) {
                if (kAddresses[j] == idx) {
                    phr19[j] ^= 1;
                    out.secded_corrected = true;
                    break;
                }
            }
        }
    }
    out.secded_uncorrectable = !secded_pass;

    // MATLAB bit2int default is MSB-first (bit2int(x,n)); phr(1:2) -> data
    // rate, phr(3:9) -> PSDU length.
    //
    // Guard against SECDED mis-correction on real RF.  A false single-bit
    // flip can inflate PSDU length (e.g. 13 -> 45 on DW1000 captures) past
    // the RF energy while the soft-chip *buffer* is still long enough.  If
    // the corrected length needs a long tail whose soft-chip energy is near
    // the noise floor relative to the uncorrected body, keep uncorrected.
    auto length_of = [](const std::vector<int8_t>& b) -> uint32_t {
        uint32_t psdu = 0;
        for (int i = 0; i < 7; ++i)
            psdu |= (static_cast<uint32_t>(b[2 + i]) << (6 - i));
        return psdu;
    };
    const uint32_t len_uncorr = length_of(sys13); // sys13 is never flipped
    const uint32_t len_corr = length_of(phr19);
    if (out.secded_corrected && len_corr > len_uncorr &&
        ns_sfd.sfd_end_chip >= 0) {
        const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
        const size_t need_c = payload_chips_needed(len_corr);
        const size_t need_u = payload_chips_needed(len_uncorr);
        if (phr_start >= 0 && need_c > need_u + 64) {
            const size_t base = static_cast<size_t>(phr_start);
            const size_t end_u = base + need_u;
            const size_t end_c = base + need_c;
            if (end_c <= soft_chips.size() && end_u < soft_chips.size()) {
                double e_body = 0.0, e_tail = 0.0;
                for (size_t i = base; i < end_u; ++i) {
                    const double v = soft_chips[i];
                    e_body += v * v;
                }
                for (size_t i = end_u; i < end_c; ++i) {
                    const double v = soft_chips[i];
                    e_tail += v * v;
                }
                const double n_body = static_cast<double>(end_u - base);
                const double n_tail = static_cast<double>(end_c - end_u);
                const double mean_body = e_body / (n_body + 1e-12);
                const double mean_tail = e_tail / (n_tail + 1e-12);
                // Tail is noise-like if its mean energy is << body.
                if (mean_tail < 0.15 * mean_body) {
                    for (int i = 0; i < 13; ++i)
                        phr19[i] = sys13[i];
                    out.secded_corrected = false;
                }
            }
        }
    }

    const int dr = (phr19[0] << 1) | phr19[1];
    static const float kDataRates[4] = { 0.11f, 0.85f, 6.81f, 27.24f };
    out.data_rate_mbps = kDataRates[dr & 3];
    out.psdu_length = length_of(phr19);
    out.phr_bits.reserve(19);
    for (int i = 0; i < 19; ++i)
        out.phr_bits.push_back(static_cast<uint8_t>(phr19[i]));
    out.ok = true;
    return true;
}

} // namespace openuwb::hrp::rx::detail

namespace openuwb::hrp::rx {
bool decode_phr_decisions(const std::vector<int8_t>& g0,
                          const std::vector<int8_t>& g1,
                          const std::vector<float>& soft_chips,
                          const NsSfdResult& ns_sfd,
                          PhrResult& out)
{
    out = PhrResult{};
    const size_t nsym = 21;
    if (g0.size() != nsym || g1.size() != nsym)
        return false;

    std::vector<int8_t> rx(2 * nsym);
    for (size_t s = 0; s < nsym; ++s) {
        rx[2 * s] = g0[s];
        rx[2 * s + 1] = g1[s];
    }
    std::vector<int8_t> decoded;
    detail::vitdec_cl3(rx.data(), nsym, decoded);
    return detail::phr_secded_parse(decoded, soft_chips, ns_sfd, out);
}

bool decode_phr_decisions_soft(const std::vector<float>& llr0,
                               const std::vector<float>& llr1,
                               const std::vector<float>& soft_chips,
                               const NsSfdResult& ns_sfd,
                               PhrResult& out)
{
    out = PhrResult{};
    const size_t nsym = 21;
    if (llr0.size() != nsym || llr1.size() != nsym)
        return false;

    std::vector<int8_t> decoded;
    detail::vitdec_cl3_soft(llr0.data(), llr1.data(), nsym, decoded);
    return detail::phr_secded_parse(decoded, soft_chips, ns_sfd, out);
}

bool stage_phr(const std::vector<float>& soft_chips,
               const openuwb::hrp::rx::DemodConfig& profile,
               const NsSfdResult& ns_sfd,
               size_t /*chips_per_symbol*/,
               PhrResult& out,
               DemodScratch& /*scratch*/)
{
    out = PhrResult{};
    if (soft_chips.empty() || !ns_sfd.ok || ns_sfd.sfd_end_chip < 0)
        return false;
    const size_t cpb = 64, cps = 512, nsym = 21;
    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    if (phr_start < 0 ||
        static_cast<size_t>(phr_start + static_cast<int64_t>(cps * nsym)) >
            soft_chips.size())
        return false;
    const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;

    // Soft-decision PHR: bprf_demod_soft() produces the same hard decisions as
    // bprf_demod() plus the per-symbol LLRs, and the soft CL-3 Viterbi is
    // strictly better informed than the hard one.  The SECDED/parse tail is
    // shared, so the PHR bit/length/rate contract is unchanged.
    std::vector<int8_t> g0, g1;
    std::vector<float> llr0, llr1;
    if (!detail::bprf_demod_soft(soft_chips, phr_start, profile.frame.code_index,
                                 nsym, cpb, cps, 0, pol, g0, g1, llr0, llr1))
        return false;
    return decode_phr_decisions_soft(llr0, llr1, soft_chips, ns_sfd, out);
}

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
bool stage_payload_fcs(const std::vector<float>& soft_chips,
                       const openuwb::hrp::rx::DemodConfig& profile,
                       const PhrResult& phr,
                       const NsSfdResult& ns_sfd,
                       size_t /*chips_per_symbol*/,
                       PayloadResult& out,
                       DemodScratch& /*scratch*/,
                       PayloadSubTimers* sub)
{
    // Diagnostic child timing of `stage_payload_us`.  `sub_guard` attributes the
    // remainder of this function to `other_us`; the named buckets are filled
    // around the exact calls that produce them.  Passing `sub == nullptr`
    // (e.g. the full-stream fallback retry, which is accounted in its own
    // bucket) disables all of it.
    detail::PayloadSubTimer sub_guard(sub);
    if (sub)
        ++sub->legacy_calls;
    out = PayloadResult{};
    if (soft_chips.empty() || !phr.ok || !ns_sfd.ok || phr.psdu_length == 0 ||
        phr.psdu_length > profile.frame.max_psdu_bytes)
        return false;
    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    if (phr_start < 0)
        return false;
    // The payload field begins right after the 21 PHR symbols (512 chips each).
    const int64_t payload_start = phr_start + static_cast<int64_t>(512 * 21);

    bool any_ok = false;

    // First run the MATLAB-equivalent production path: reported PHR length,
    // NS-SFD polarity, hard BPM decisions and hard truncated Viterbi.  The
    // RF experiments below (length neighborhood, opposite polarity and soft
    // Viterbi) are fallbacks; they must not hide a valid fixed-length decode
    // or replace it with a shorter accidental RS codeword.
    {
        const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;
        const size_t psdu_bits = static_cast<size_t>(phr.psdu_length) * 8;
        const size_t num_blocks = (psdu_bits + 329) / 330;
        const size_t nsym = psdu_bits + 48 * num_blocks;
        std::vector<int8_t> g0p, g1p, g0, g1;
        const auto t_soft = std::chrono::steady_clock::now();
        const bool demod_ok =
            detail::bprf_demod(soft_chips, phr_start, profile.frame.code_index, 21,
                               64, 512, 0, pol, g0p, g1p) &&
            detail::bprf_demod(soft_chips, payload_start, profile.frame.code_index,
                               nsym, 8, 64, 1344, pol, g0, g1);
        if (sub)
            sub->soft_us += detail::payload_elapsed_us(t_soft);
        if (demod_ok) {
            if (detail::decode_payload_hard(g0p, g1p, g0, g1, psdu_bits, out,
                                            sub)) {
                any_ok = true;
                if (out.fcs_pass)
                    return true;
            }
        }
    }

    // Only the reported PHR length is retried.  PHR has already passed SECDED,
    // and the retired ±2 neighborhood multiplied both the CRC-16 false-positive
    // risk and the bad-packet tail latency (up to 10 full soft-decode rounds)
    // without a measured recall gain.
    const uint32_t L = phr.psdu_length;
    const size_t psdu_bits = static_cast<size_t>(L) * 8;
    const size_t num_blocks = (psdu_bits + 329) / 330;
    const size_t nsym = psdu_bits + 48 * num_blocks;
    const size_t total = 21 + nsym;

    // Try reported SFD polarity first, then the opposite.  On real RF the
    // NS-SFD sign can flip relative to the payload field even when the
    // magnitude metric is high; one polarity yields RS+FCS, the other fails.
    const int8_t pol0 = (ns_sfd.polarity < 0) ? -1 : 1;
    const int8_t pols[2] = { pol0, static_cast<int8_t>(-pol0) };
    // Buffers live outside the polarity loop: a failed packet is exactly the
    // path that must not pay for repeated heap growth.
    std::vector<int8_t> g0p, g1p, g0, g1;
    std::vector<float> llr0p, llr1p, llr0, llr1;
    std::vector<float> llr0j(total), llr1j(total);
    std::vector<int8_t> decoded;
    std::vector<int8_t> rs_cw;
    std::vector<int8_t> psdu_bits_out;
    for (int8_t pol : pols) {
        if (sub)
            ++sub->legacy_soft_rounds;
        const auto t_soft = std::chrono::steady_clock::now();
        const bool soft_ok =
            detail::bprf_demod_soft(soft_chips, phr_start,
                                    profile.frame.code_index, 21, 64, 512, 0,
                                    pol, g0p, g1p, llr0p, llr1p) &&
            detail::bprf_demod_soft(soft_chips, payload_start,
                                    profile.frame.code_index, nsym, 8, 64,
                                    1344, pol, g0, g1, llr0, llr1);
        if (sub)
            sub->soft_us += detail::payload_elapsed_us(t_soft);
        if (!soft_ok)
            continue;

        for (size_t s = 0; s < 21; ++s) {
            llr0j[s] = llr0p[s];
            llr1j[s] = llr1p[s];
        }
        for (size_t s = 0; s < nsym; ++s) {
            llr0j[s + 21] = llr0[s];
            llr1j[s + 21] = llr1[s];
        }
        const auto t_vit = std::chrono::steady_clock::now();
        detail::vitdec_cl3_soft(llr0j.data(), llr1j.data(), total, decoded);
        if (sub)
            sub->viterbi_us += detail::payload_elapsed_us(t_vit);
        if (decoded.size() < total)
            continue;

        rs_cw.assign(decoded.begin() + 19, decoded.begin() + (total - 2));
        if (rs_cw.size() != nsym)
            continue;

        const auto t_rs = std::chrono::steady_clock::now();
        const bool rs_ok =
            detail::rs_decode_stream(rs_cw, psdu_bits, psdu_bits_out);
        if (sub)
            sub->rs_us += detail::payload_elapsed_us(t_rs);
        if (!rs_ok)
            continue;

        // PSDU assembly + FCS: bit packing, CRC-16 and the comparison.
        const auto t_crc = std::chrono::steady_clock::now();
        const size_t nbytes = psdu_bits_out.size() / 8;
        PayloadResult cand;
        cand.bytes.resize(nbytes);
        for (size_t i = 0; i < nbytes; ++i) {
            uint8_t b = 0;
            for (int bit = 0; bit < 8; ++bit)
                b |= static_cast<uint8_t>(psdu_bits_out[8 * i + bit])
                     << bit;
            cand.bytes[i] = b;
        }
        cand.bits.assign(psdu_bits_out.begin(), psdu_bits_out.end());
        if (nbytes >= 2) {
            cand.calculated_fcs =
                detail::crc16_802154(cand.bytes.data(), nbytes - 2);
            cand.received_fcs =
                static_cast<uint16_t>(cand.bytes[nbytes - 2]) |
                (static_cast<uint16_t>(cand.bytes[nbytes - 1]) << 8);
            cand.fcs_pass =
                (cand.received_fcs == cand.calculated_fcs);
        }
        cand.ok = true;
        if (sub)
            sub->crc_us += detail::payload_elapsed_us(t_crc);
        if (!any_ok || cand.fcs_pass) {
            out = cand;
            any_ok = true;
        }
        if (out.fcs_pass)
            return true;
    }
    return any_ok;
}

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
    std::vector<int8_t> local_g0p, local_g1p;
    std::vector<int8_t>& g0 = scratch.fused.g0;
    std::vector<int8_t>& g1 = scratch.fused.g1;
    const std::vector<int8_t>* g0p = phr_g0;
    const std::vector<int8_t>* g1p = phr_g1;
    {
        // PHR re-demod (only when the fused PHR stage supplied no decisions) and
        // the BPM decisions belong to the metric-generation bucket.
        detail::PayloadSubBucket soft_bucket(sub, &PayloadSubTimers::soft_us);
        if (g0p || g1p) {
            if (!g0p || !g1p || g0p->size() != 21 || g1p->size() != 21) {
                stamp_decode();
                return false;
            }
        } else {
            if (!detail::bprf_demod(prefix_soft_chips, phr_start,
                                    profile.frame.code_index, 21, 64, 512, 0, pol,
                                    local_g0p, local_g1p)) {
                stamp_decode();
                return false;
            }
            g0p = &local_g0p;
            g1p = &local_g1p;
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

