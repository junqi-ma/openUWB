// SPDX-License-Identifier: GPL-3.0-or-later
#include "../bpm/bpm_correlator.h"
#include "../channel/cir_estimator.h"
#include "../sync/sfd_locator.h"
#include "frame_decoder.h"
#include "payload_timing.h"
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
#include <utility>
#include <vector>



namespace openuwb::hrp::rx {
bool prepare_phr_pn_sequence(DemodWorkspace& workspace, size_t code_index)
{
    const size_t nbits =
        kPhrSymbols * kPhrChipsPerBurst;
    if (workspace.bpm_phr.code_index == code_index &&
        workspace.bpm_phr.pn.size() == nbits)
        return true;
    if (!detail::bprf_spreading(workspace.bpm_phr.pn, code_index,
                                kPhrScramOffset, nbits)) {
        workspace.bpm_phr.code_index = 0;
        workspace.bpm_phr.pn.clear();
        workspace.bpm_phr.reset_decisions();
        return false;
    }
    workspace.bpm_phr.code_index = code_index;
    workspace.bpm_phr.reset_decisions();
    return true;
}

namespace {
struct FrameTapWindow {
    ActiveTapWindow active;
    std::array<std::complex<float>, 4> impulse{};
    const std::complex<float>* taps = nullptr;
    const std::complex<float>* bank = nullptr;
    size_t bins = 0;

    bool prepare(const CirResult& cir, const CirConfig& config, bool sfo,
                 DemodWorkspace& workspace)
    {
        const size_t count = cir.cir_filter_taps.size();
        const bool bypass = config.soft_chip_mode == CirSoftChipMode::Bypass;
        const size_t peak = cir.peak_tap < count ? cir.peak_tap : 0;
        const auto* source = cir.cir_filter_taps.data();
        active = {0, count};
        if (bypass) {
            active = {peak, 1};
            if (sfo) {
                // A delayed impulse has Catmull-Rom support on peak-1..peak+2.
                // Keep the original CIR edges when the impulse is near an end.
                active.offset = peak > 0 ? peak - 1 : 0;
                active.count = std::min(count, peak + 3) - active.offset;
            }
            impulse[peak - active.offset] = {1.0f, 0.0f};
            taps = impulse.data();
        } else {
            if (config.adaptive_taps)
                active = select_active_tap_window(source, count, config.pre_samples,
                                                  cir.peak_tap);
            taps = source + active.offset;
        }
        if (!sfo)
            return true;

        bins = kSfoPhaseBins;
        auto& storage = workspace.frac_cir_bank;
        const size_t bank_taps = bypass ? active.count : count;
        storage.resize(bins * bank_taps);
        if (!build_fractional_cir_bank(bypass ? taps : source, bank_taps,
                                       bins, storage.data()))
            return false;
        if (active.count != bank_taps) {
            // Interpolate and normalize the full CIR before slicing each bin.
            for (size_t b = 0; b < bins; ++b) {
                const auto* src = storage.data() + b * bank_taps + active.offset;
                auto* dst = storage.data() + b * active.count;
                for (size_t q = 0; q < active.count; ++q)
                    dst[q] = src[q];
            }
            storage.resize(bins * active.count);
        }
        bank = storage.data();
        return true;
    }
};
} // namespace

bool decode_phr_field(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const CirResult& cir,
                         const std::vector<float>& prefix_soft_chips,
                         const NsSfdResult& ns_sfd,
                         PhrResult& out,
                         DemodWorkspace& workspace,
                         uint64_t& template_us,
                         uint64_t& correlate_us,
                         uint64_t& decode_us,
                         uint64_t& decode_ns,
                         size_t& symbols_out,
                         double cfo_w_rad,
                         const WorkSampleProvider* provider)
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
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (tap_count != profile.cir.pre_samples + profile.cir.post_samples)
        return false;
    const bool sfo_track =
        !integer_chip_grid_at(cir.samples_per_chip,
                              kSamplesPerChip,
                              kIntegerGridCeilingPpm * 1e-6);
    if (profile.cir.pre_samples > tap_count)
        return false;
    if (!workspace.softchip.prepared || !std::isfinite(workspace.softchip.rot.real()) ||
        !std::isfinite(workspace.softchip.rot.imag()))
        return false;

    const int64_t chip_start =
        timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0 || static_cast<int64_t>(n) <= chip_start)
        return false;

    const auto t_plan0 = std::chrono::steady_clock::now();
    if (!prepare_phr_pn_sequence(workspace, profile.frame.code_index))
        return false;
    const auto t_plan1 = std::chrono::steady_clock::now();
    const uint64_t plan_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(t_plan1 - t_plan0)
            .count());

    FrameTapWindow window;
    if (!window.prepare(cir, profile.cir, sfo_track, workspace))
        return false;

    const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;
    Timings timings;
    Metrics2& pm = workspace.bpm_phr.metrics2;
    const DdPllConfig pll{};
    // Known-hop 2-candidate PHR on raw IQ with fused CFO + optional SFO bank.
    if (!correlate_bpm_field(
            rx, n, window.taps, window.active.count, chip_start,
            sfo_track ? cir.samples_per_chip
                      : static_cast<double>(kSamplesPerChip),
            BpmFieldSpec::Phr(phr_start),
            workspace.bpm_phr.pn.data(), pol, workspace.softchip.rot,
            cfo_w_rad, pll, pm, workspace.bpm_phr.kernel, &timings,
            /*write_complex=*/true, window.bank, window.bins, provider, tap_count, window.active.offset))
        return false;
    workspace.bpm_phr.metrics2_valid = true;
    template_us = plan_us + timings.template_update_us;
    correlate_us = timings.correlate_us;

    // Decisions from the two known-hop metrics.
    auto& pg0 = workspace.bpm_phr.g0;
    auto& pg1 = workspace.bpm_phr.g1;
    pg0.resize(kPhrSymbols);
    pg1.resize(kPhrSymbols);
    for (size_t s = 0; s < kPhrSymbols; ++s) {
        const float a = pm.m0[s];
        const float b = pm.m1[s];
        pg0[s] = (std::abs(a) >= std::abs(b)) ? 0 : 1;
        const float best = (pg0[s] == 0) ? a : b;
        pg1[s] = (best < 0.0f) ? 1 : 0;
    }

    const auto t_decode0 = std::chrono::steady_clock::now();
    const bool decoded = detail::decode_phr_biorth_soft(
        pm.m0.data(), pm.m1.data(), prefix_soft_chips, ns_sfd, out);

    // Only publish the cache once the decode succeeded: a failed PHR must not
    // leave decisions/LLRs that a later stage could mistake for this packet's.
    workspace.bpm_phr.decisions_valid = decoded;
    decode_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - t_decode0)
            .count());
    decode_us = decode_ns / 1000;
    symbols_out = kPhrSymbols;
    if (!decoded) {
        workspace.bpm_phr.reset_decisions();
        return false;
    }
    return true;
}

} // namespace openuwb::hrp::rx

// ---- demod_payload.h ----

namespace openuwb::hrp::rx {
bool prepare_payload_pn_sequence(DemodWorkspace& workspace,
                              size_t code_index,
                              size_t symbols)
{
    const size_t nbits = symbols * kChipsPerBurst;
    if (workspace.bpm_payload.code_index == code_index &&
        workspace.bpm_payload.symbols == symbols &&
        workspace.bpm_payload.pn.size() == nbits)
        return true;
    if (!detail::bprf_spreading(workspace.bpm_payload.pn, code_index, 1344, nbits)) {
        workspace.bpm_payload.code_index = 0;
        workspace.bpm_payload.symbols = 0;
        workspace.bpm_payload.pn.clear();
        return false;
    }
    workspace.bpm_payload.code_index = code_index;
    workspace.bpm_payload.symbols = symbols;
    return true;
}

bool decode_payload_field(const std::complex<float>* rx,
                             size_t n,
                             const openuwb::hrp::rx::DemodConfig& profile,
                             const TimingResult& timing,
                             const CirResult& cir,
                             const std::vector<float>& prefix_soft_chips,
                             const NsSfdResult& ns_sfd,
                             const PhrResult& phr,
                             PayloadResult& out,
                             DemodWorkspace& workspace,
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
                             double cfo_w_rad,
                             const WorkSampleProvider* provider)
{
    // Diagnostic child timing of `stage_payload_us`.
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
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (tap_count != profile.cir.pre_samples + profile.cir.post_samples)
        return false;
    const bool sfo_track =
        !integer_chip_grid_at(cir.samples_per_chip,
                              kSamplesPerChip,
                              kIntegerGridCeilingPpm * 1e-6);
    if (profile.cir.pre_samples > tap_count)
        return false;
    if (!workspace.softchip.prepared || std::norm(workspace.softchip.rot) <= 0.0f ||
        !std::isfinite(workspace.softchip.rot.real()) ||
        !std::isfinite(workspace.softchip.rot.imag()))
        return false;

    const int64_t chip_start =
        timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0 || static_cast<int64_t>(n) <= chip_start)
        return false;
    const int64_t max_chip =
        (static_cast<int64_t>(n) - 1 - chip_start) /
        static_cast<int64_t>(kSamplesPerChip);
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
    const size_t final_budget = frame_chip_budget(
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
                            static_cast<int64_t>(kChipsPerSymbol) >
        static_cast<int64_t>(stream_chips))
        return false;

    const int8_t pol = (ns_sfd.polarity < 0) ? -1 : 1;
    const std::complex<float> rot = workspace.softchip.rot;
    const double cfo_eff = cfo_w_rad;
    Timings timings;
    {
        // PN build + known-hop 2-candidate correlation is the fused "soft bit"
        // generation; it is the soft bucket of this path.
        detail::PayloadSubBucket soft_bucket(sub, &PayloadSubTimers::soft_us);
        const auto t_plan0 = std::chrono::steady_clock::now();
        if (!prepare_payload_pn_sequence(workspace, profile.frame.code_index, symbols))
            return false;
        const auto t_plan1 = std::chrono::steady_clock::now();
        const uint64_t plan_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_plan1 -
                                                                  t_plan0)
                .count());

        if (sub)
            ++sub->fused_metric_passes;
        FrameTapWindow window;
        if (!window.prepare(cir, profile.cir, sfo_track, workspace))
            return false;
        const DdPllConfig pll{};
        if (!correlate_bpm_field(
                rx, n, window.taps, window.active.count, chip_start,
                sfo_track
                    ? cir.samples_per_chip
                    : static_cast<double>(kSamplesPerChip),
                BpmFieldSpec::Payload(payload_start, symbols),
                workspace.bpm_payload.pn.data(), pol, rot,
                cfo_eff, pll, workspace.bpm_payload.metrics2,
                workspace.bpm_payload.kernel, &timings, /*write_complex=*/false,
                window.bank, window.bins, provider, tap_count, window.active.offset))
            return false;
        workspace.bpm_payload.metrics2_valid = true;
        for (float v : workspace.bpm_payload.metrics2.m0)
            if (!std::isfinite(v))
                return false;
        for (float v : workspace.bpm_payload.metrics2.m1)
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
    std::vector<int8_t>& g0 = workspace.bpm_payload.g0;
    std::vector<int8_t>& g1 = workspace.bpm_payload.g1;
    const std::vector<int8_t>* g0p = phr_g0;
    const std::vector<int8_t>* g1p = phr_g1;
    {
        detail::PayloadSubBucket soft_bucket(sub, &PayloadSubTimers::soft_us);
        if (!g0p || !g1p || g0p->size() != 21 || g1p->size() != 21) {
            stamp_decode();
            return false;
        }
        const auto& a = workspace.bpm_payload.metrics2.m0;
        const auto& b = workspace.bpm_payload.metrics2.m1;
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
        *g0p, *g1p, g0, g1, psdu_bits, out, sub, &workspace.bpm_payload.decode);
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
    if (workspace.bpm_phr.metrics2_valid &&
        workspace.bpm_phr.metrics2.m0.size() == 21) {
        const float* bm0 = workspace.bpm_payload.metrics2.m0.data();
        const float* bm1 = workspace.bpm_payload.metrics2.m1.data();
        PayloadResult ml_out;
        const bool ml_decoded = detail::decode_payload_biorth_soft(
            workspace.bpm_phr.metrics2.m0.data(),
            workspace.bpm_phr.metrics2.m1.data(), bm0, bm1, symbols,
            psdu_bits, ml_out, sub, &workspace.bpm_payload.decode, /*terminated=*/true,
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
        auto& v0 = workspace.bpm_payload.biorth_m0;
        auto& v1 = workspace.bpm_payload.biorth_m1;
        v0.resize(symbols);
        v1.resize(symbols);
        const auto& ma = workspace.bpm_payload.metrics2.m0;
        const auto& mb = workspace.bpm_payload.metrics2.m1;
        for (size_t s = 0; s < symbols; ++s) {
            v0[s] = -ma[s];
            v1[s] = -mb[s];
        }
        float np0[kPhrSymbols];
        float np1[kPhrSymbols];
        for (size_t s = 0; s < kPhrSymbols; ++s) {
            np0[s] = -workspace.bpm_phr.metrics2.m0[s];
            np1[s] = -workspace.bpm_phr.metrics2.m1[s];
        }
        PayloadResult pol_out;
        const bool pol_decoded = detail::decode_payload_biorth_soft(
            np0, np1, v0.data(), v1.data(), symbols, psdu_bits, pol_out, sub,
            &workspace.bpm_payload.decode, /*terminated=*/true, /*enable_clip=*/true);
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

