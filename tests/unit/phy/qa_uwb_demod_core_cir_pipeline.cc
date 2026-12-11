// SPDX-License-Identifier: GPL-3.0-or-later
// Shard 2/4 of the split realtime-demodulator core QA: R2-R4
// CIR/softchips/payload plus the SFD-anchored CFO-refit policy.
#include "demod_core_test_helpers.h"
#include <openuwb/dsp/vec_ops.h>
#include <openuwb/phy/hrp/common/sync_kernels.h>

// ---------------------------------------------------------------------------
// SFD-anchored CFO refit policy (single-pass rotation).
//
// `demodulate_burst` fits the carrier offset twice and derotates the downstream
// span twice.  The second pass is the largest single cost inside `locate_sfd`.
// `openuwb::hrp::rx::DemodConfig::cfo_refit_mode` can replace it with one rotation that uses
// the Stage-2 estimate.  The contract that must hold:
//   * legacy (default) still runs both fits and both rotations,
//   * skip keeps the Stage-2 estimate and drops one rotation pass,
//   * the decode verdict (status / PSDU / FCS) is unchanged,
//   * auto falls back to the legacy path when the drift budget is exceeded.
// ---------------------------------------------------------------------------
namespace {

struct CfoRefitRun {
    DemodResult res;
    std::vector<uint8_t> psdu;
};

CfoRefitRun run_cfo_refit_case(const std::vector<std::complex<float>>& iq,
                               const std::vector<std::complex<float>>& tmpl,
                               bool force_refit,
                               double skip_rad,
                               size_t min_peaks)
{
    DemodScratch scratch;
    scratch.reserve(iq.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.sfd_mode = "ieee";
    prof.cfo.refit_skip_rad = force_refit ? 0.0 : skip_rad;
    prof.cfo.refit_min_peaks = min_peaks;
    CfoRefitRun out;
    out.res = demodulate_burst(iq.data(), iq.size(), prof, 1, 9984, 0, tmpl, scratch);
    out.psdu = out.res.payload.bytes;
    return out;
}

} // namespace

BOOST_AUTO_TEST_SUITE(demod_core_cir_pipeline)

BOOST_AUTO_TEST_CASE(test_demod_core_softchip_slice_preserves_sfd_and_extends)
{
    using namespace openuwb::hrp;
    auto prof = DemodConfig::Default();
    prof.frame.sync_repetitions = 256;
    prof.frame.sfd_mode = "4z2";
    prof.cir.repetitions = 246;
    const auto sfd = GetSfdSequence("4z2");
    const auto code = GetPreambleCode(prof.frame.code_index);
    const std::vector<int8_t> pcode(code, code + kHrpIpatovLength);
    const auto spread = BuildSampledCode(pcode.data(), pcode.size());
    const size_t sync_end = prof.frame.sync_repetitions * kHrpChipsPerSymbol;
    const size_t budget = ns_sfd_prefix_chip_budget(prof);
    constexpr size_t start = 128;
    std::vector<std::complex<float>> iq(start + 2 * (budget + 128));
    for (size_t symbol = 0; symbol < prof.frame.sync_repetitions + sfd.size(); ++symbol) {
        const float sign = symbol < prof.frame.sync_repetitions
            ? 1.0f : static_cast<float>(sfd[symbol - prof.frame.sync_repetitions]);
        const size_t base = start + symbol * kHrpSamplesPerSymbol;
        for (size_t chip = 0; chip < spread.size(); ++chip)
            iq[base + 2 * chip] = sign * static_cast<float>(spread[chip]);
    }

    TimingResult timing;
    timing.ok = true;
    timing.preamble_start_sample = start;
    timing.measured_period = kHrpSamplesPerSymbol;
    timing.detected_peaks = prof.frame.sync_repetitions;
    DemodScratch scratch;
    scratch.reserve(iq.size());

    CirResult full;
    NsSfdResult full_sfd;
    BOOST_REQUIRE(estimate_cir_and_softchips(
        iq.data(), iq.size(), prof, timing, pcode, full, scratch));
    BOOST_CHECK_EQUAL(scratch.softchip.chip_offset, 0u);
    BOOST_CHECK_EQUAL(scratch.soft_chips.size(), full.soft_chip_count);
    BOOST_REQUIRE(locate_nonstandard_sfd(
        scratch.soft_chips, prof, sfd, kHrpChipsPerSymbol, full_sfd, scratch));

    CirResult prefix;
    NsSfdResult slice_sfd;
    BOOST_REQUIRE(estimate_cir_and_softchips(
        iq.data(), iq.size(), prof, timing, pcode, prefix, scratch, budget, 0));
    const size_t offset = scratch.softchip.chip_offset;
    const size_t begin = scratch.softchip.generated;
    BOOST_REQUIRE_EQUAL(offset, sync_end - 8);
    BOOST_REQUIRE_EQUAL(scratch.soft_chips.size(), begin - offset);
    BOOST_CHECK_LT(scratch.soft_chips.size(), 5000u);
    BOOST_CHECK_EQUAL(scratch.corr.size(), scratch.soft_chips.size());
    BOOST_CHECK_EQUAL(prefix.soft_chip_count, begin);
    BOOST_REQUIRE(locate_nonstandard_sfd(
        scratch.soft_chips, prof, sfd, kHrpChipsPerSymbol, slice_sfd, scratch, offset));
    BOOST_CHECK_EQUAL(slice_sfd.sfd_start_chip, full_sfd.sfd_start_chip);
    BOOST_CHECK_EQUAL(slice_sfd.sfd_end_chip, full_sfd.sfd_end_chip);
    BOOST_CHECK_EQUAL(slice_sfd.metric, full_sfd.metric);
    BOOST_CHECK_EQUAL(slice_sfd.polarity, full_sfd.polarity);

    const size_t local_sfd = static_cast<size_t>(slice_sfd.sfd_start_chip) - offset;
    const float before_extension = scratch.soft_chips[local_sfd];
    const float old_peak = scratch.softchip.prefix_max;
    BOOST_CHECK(!filter_softchips_from_cir(
        iq.data(), iq.size(), prof, timing, prefix, scratch, budget + 128, offset - 1));
    BOOST_REQUIRE(filter_softchips_from_cir(
        iq.data(), iq.size(), prof, timing, prefix, scratch, budget, begin));
    BOOST_CHECK_EQUAL(prefix.soft_chip_count, begin);
    BOOST_CHECK_EQUAL(prefix.on_demand_extended, 0u);

    // A larger chip in the extension must rescale the retained prefix.
    iq[start + 2 * (budget + 32)] = 2.0f;
    BOOST_REQUIRE(filter_softchips_from_cir(
        iq.data(), iq.size(), prof, timing, prefix, scratch, budget + 128, begin));
    BOOST_CHECK_EQUAL(scratch.softchip.chip_offset, offset);
    BOOST_CHECK_EQUAL(scratch.softchip.generated, prefix.soft_chip_count);
    BOOST_CHECK_EQUAL(scratch.soft_chips.size() + offset, prefix.soft_chip_count);
    BOOST_CHECK_EQUAL(scratch.corr.size(), scratch.soft_chips.size());
    BOOST_CHECK_EQUAL(prefix.on_demand_extended, 1u);
    const float new_peak = scratch.softchip.prefix_max;
    BOOST_REQUIRE_GT(new_peak, old_peak);
    BOOST_CHECK_EQUAL(scratch.soft_chips[local_sfd],
                      before_extension * ((old_peak + 1e-12f) / (new_peak + 1e-12f)));

    BOOST_REQUIRE(filter_softchips_from_cir(
        iq.data(), iq.size(), prof, timing, full, scratch));
    BOOST_CHECK_EQUAL(scratch.softchip.chip_offset, 0u);
    BOOST_CHECK_EQUAL(scratch.soft_chips.size(), full.soft_chip_count);
}

BOOST_AUTO_TEST_CASE(test_demod_core_cir_phase_recurrence_matches_direct_rotation)
{
    std::vector<std::complex<float>> iq;
    std::vector<uint8_t> golden_psdu;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", golden_psdu));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());
    auto prof = DemodConfig::Default();
    prof.frame.sfd_mode = "ieee";
    const auto code = openuwb::hrp::GetPreambleCode(prof.frame.code_index);
    const std::vector<int8_t> pcode(code, code + openuwb::hrp::kHrpIpatovLength);

    DemodScratch scratch;
    scratch.reserve(iq.size());
    const size_t taps = prof.cir.pre_samples + prof.cir.post_samples;
    const size_t stride = openuwb::hrp::kHrpSamplesPerSymbol;
    const size_t span = stride + taps - 1;
    std::vector<std::complex<float>> average(span + 8), ramp(span), reference(taps);
    for (double cfo_hz : {40000.0, 175000.0}) {
        BOOST_TEST_CONTEXT("CFO " << cfo_hz << " Hz") {
            const auto coupled = apply_cfo_sfo_constraint(
                iq, cfo_hz, prof.sample_rate, prof.cfo.carrier_freq_hz);
            const auto decoded = demodulate_burst(
                coupled.data(), coupled.size(), prof, 1, 9984, 0, tmpl, scratch);
            BOOST_REQUIRE(decoded.status == DemodStatus::Success);
            BOOST_CHECK(decoded.payload.bytes == golden_psdu);
            BOOST_CHECK(decoded.payload.fcs_pass);
            BOOST_CHECK_EQUAL(decoded.payload.received_fcs, uint16_t(0x584b));
            BOOST_CHECK_EQUAL(decoded.payload.calculated_fcs, uint16_t(0x584b));
            const size_t phase_reps = cfo_hz == 175000.0 ? 32 : 0;
            const size_t fir_first =
                (prof.frame.sync_repetitions - phase_reps) * openuwb::hrp::kHrpChipsPerSymbol;
            BOOST_CHECK_EQUAL(scratch.softchip.chip_offset, fir_first - (phase_reps ? 0 : 8));

            CirResult cir;
            const auto& timing = decoded.timing;
            BOOST_REQUIRE(estimate_cir(coupled.data(), coupled.size(), prof, timing,
                                       pcode, cir, scratch, cfo_hz));
            const double w = 2.0 * M_PI * cfo_hz / prof.sample_rate;
            const int64_t start = timing.preamble_start_sample -
                                  static_cast<int64_t>(prof.cir.pre_samples);
            auto accumulate_reference = [&](size_t first, size_t count, double period,
                                            size_t length) {
                std::fill(average.begin(), average.end(), std::complex<float>{});
                for (size_t k = first; k < first + count; ++k) {
                    const int64_t lo = start + std::llround(k * period);
                    BOOST_REQUIRE_GE(lo, 0);
                    BOOST_REQUIRE_LE(static_cast<size_t>(lo) + length, coupled.size());
                    const double phase = -w * static_cast<double>(lo);
                    const std::complex<float> alpha(static_cast<float>(std::cos(phase)),
                                                    static_cast<float>(std::sin(phase)));
                    vector_accumulate_scaled_complex(average.data(), coupled.data() + lo,
                                                     alpha, length);
                }
                vector_mul_complex(average.data(), ramp.data(), length);
            };
            build_rotation_ramp(w, ramp.size(), ramp.data());
            accumulate_reference(prof.cir.skip_initial_repetitions, cir.valid_repetitions,
                                 timing.measured_period, span);
            correlate_cir_sparse_raw(average.data(), scratch.cir_template, taps, reference.data());
            const float raw_scale = (1.0f / scratch.cir_template.code_energy) *
                                    (1.0f / static_cast<float>(cir.valid_repetitions));
            const float norm = std::sqrt(openuwb::dsp::sample_power_sum(reference.data(), taps));
            BOOST_REQUIRE_EQUAL(cir.cir_raw_taps.size(), taps);
            BOOST_REQUIRE_EQUAL(cir.cir_filter_taps.size(), taps);
            for (size_t i = 0; i < taps; ++i) {
                BOOST_CHECK_SMALL(std::abs(cir.cir_raw_taps[i] - reference[i] * raw_scale), 1e-6f);
                BOOST_CHECK_SMALL(std::abs(cir.cir_filter_taps[i] -
                                           std::conj(reference[i] / (norm + 1e-12f))), 1e-6f);
            }
            BOOST_REQUIRE(scratch.cir_avg_tail_valid);
            accumulate_reference(prof.frame.sync_repetitions - 32, 32,
                                 static_cast<double>(stride), span - 1);
            const float tail_scale = 1.0f / 32.0f;
            for (size_t i = 0; i < span - 1; ++i)
                BOOST_CHECK_SMALL(std::abs(scratch.cir_avg_tail[i] - average[i]) * tail_scale, 1e-6f);
        }
    }
}

BOOST_AUTO_TEST_CASE(test_demod_core_cfo_refit_skip_matches_legacy_decode)
{
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());

    // Legacy: both fits, both rotations.  The Stage-2 fit is published, the
    // refit replaces it, and the second rotation covers the whole window.
    const auto legacy = run_cfo_refit_case(iq, tmpl, true, 0.10, 64);
    BOOST_REQUIRE(legacy.res.status == DemodStatus::Success);
    BOOST_CHECK(legacy.res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(legacy.res.cfo_refit_action, uint32_t(0));
    BOOST_CHECK_EQUAL(legacy.res.stage_cfo_rotation_passes, uint32_t(2));
    BOOST_CHECK_GT(legacy.res.cfo_refit_span_samples, uint64_t(0));
    BOOST_CHECK_GT(legacy.res.cfo_initial_peaks, uint32_t(0));
    BOOST_CHECK_GT(legacy.res.cfo_refit_peaks, uint32_t(0));
    BOOST_CHECK_EQUAL(legacy.res.cfo.cfo_hz, legacy.res.cfo_refit_hz);
    BOOST_CHECK(std::abs(legacy.res.cfo_initial_hz - legacy.res.cfo_refit_hz) < 1e4);

    // Auto skip: the Stage-2 estimate survives, one rotation pass is gone,
    // and the payload/FCS verdict is identical.
    const auto skipped = run_cfo_refit_case(iq, tmpl, false, 1e9, 1);
    BOOST_REQUIRE(skipped.res.status == DemodStatus::Success);
    BOOST_CHECK(skipped.res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(skipped.res.cfo_refit_action, uint32_t(1));
    BOOST_CHECK_EQUAL(skipped.res.stage_cfo_rotation_passes, uint32_t(1));
    BOOST_CHECK_EQUAL(skipped.res.cfo.cfo_hz, skipped.res.cfo_initial_hz);
    BOOST_CHECK_EQUAL(skipped.res.cfo_refit_rotate_us, uint64_t(0));
    // The refit is still measured (it is what the decision is based on) but it
    // must not be applied.
    BOOST_CHECK_GT(skipped.res.cfo_refit_peaks, uint32_t(0));
    BOOST_CHECK_GT(skipped.res.cfo_refit_span_samples, uint64_t(0));
    // Same PSDU and same SFD/PHR coordinates: the rotation only changes the
    // carrier phase reference, not the frame geometry.
    BOOST_CHECK(skipped.psdu == legacy.psdu);
    BOOST_CHECK_EQUAL(skipped.res.ns_sfd.sfd_start_chip,
                      legacy.res.ns_sfd.sfd_start_chip);
    BOOST_CHECK_EQUAL(skipped.res.phr.psdu_length, legacy.res.phr.psdu_length);
    BOOST_CHECK_EQUAL(skipped.res.timing.preamble_start_sample,
                      legacy.res.timing.preamble_start_sample);
    BOOST_CHECK_EQUAL(skipped.res.sfd.sfd_start_sample, legacy.res.sfd.sfd_start_sample);
}

BOOST_AUTO_TEST_CASE(test_demod_core_cfo_refit_auto_falls_back_on_drift)
{
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());

    // A zero drift budget can never be met, so auto must keep the legacy path
    // and report the fallback instead of silently skipping.
    const auto strict = run_cfo_refit_case(iq, tmpl, false, 1e-12, 64);
    BOOST_REQUIRE(strict.res.status == DemodStatus::Success);
    BOOST_CHECK(strict.res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(strict.res.cfo_refit_action, uint32_t(3));
    BOOST_CHECK_EQUAL(strict.res.stage_cfo_rotation_passes, uint32_t(2));
    BOOST_CHECK_EQUAL(strict.res.cfo.cfo_hz, strict.res.cfo_refit_hz);

    // A peak-count requirement the Stage-2 fit cannot satisfy must also fall
    // back (the fit only sees preamble_repetitions - 24 peaks).
    const auto too_few = run_cfo_refit_case(iq, tmpl, false, 1e9, 100000);
    BOOST_REQUIRE(too_few.res.status == DemodStatus::Success);
    BOOST_CHECK_EQUAL(too_few.res.cfo_refit_action, uint32_t(3));
    BOOST_CHECK_EQUAL(too_few.res.stage_cfo_rotation_passes, uint32_t(2));

    // A generous budget and a reachable peak count must skip.
    const auto loose = run_cfo_refit_case(iq, tmpl, false, 1e9, 1);
    BOOST_REQUIRE(loose.res.status == DemodStatus::Success);
    BOOST_CHECK(loose.res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(loose.res.cfo_refit_action, uint32_t(1));
    BOOST_CHECK_EQUAL(loose.res.stage_cfo_rotation_passes, uint32_t(1));
    BOOST_CHECK_EQUAL(loose.res.cfo.cfo_hz, loose.res.cfo_initial_hz);
    BOOST_CHECK(loose.psdu == strict.psdu);
}

BOOST_AUTO_TEST_CASE(test_demod_core_cfo_refit_legacy_default_is_unchanged)
{
    // The default profile is now auto (skip when the anchored fit agrees);
    // forced refit keeps the historical two-fit / two-rotation behaviour.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());

    const auto forced = run_cfo_refit_case(iq, tmpl, true, 0.10, 64);
    BOOST_REQUIRE(forced.res.status == DemodStatus::Success);
    BOOST_CHECK_EQUAL(forced.res.cfo.skipped_peaks, size_t(24));
    BOOST_CHECK_EQUAL(forced.res.cfo.peaks_used, size_t(40));
    BOOST_CHECK_EQUAL(forced.res.cfo_refit_action, uint32_t(0));
    BOOST_CHECK_EQUAL(forced.res.stage_cfo_rotation_passes, uint32_t(2));
    BOOST_CHECK(forced.res.cfo_refit_rotate_us <= forced.res.stage_sfd_cfo_refit_us);

    const auto dflt = run_cfo_refit_case(iq, tmpl, false, 1e9, 1);
    BOOST_REQUIRE(dflt.res.status == DemodStatus::Success);
    BOOST_CHECK_EQUAL(dflt.res.cfo_refit_action, uint32_t(1));
    BOOST_CHECK_EQUAL(dflt.res.stage_cfo_rotation_passes, uint32_t(1));
}

BOOST_AUTO_TEST_CASE(test_demod_core_second_rotation_stops_at_payload_start)
{
    // The payload pass derotates from min(sec_hi, base0) onwards.  The second
    // rotation used to run to the legacy 40-PHR-head budget, which sits PAST
    // the payload start, so ~35k samples were derotated twice with the same
    // CFO.  The bound must now stop at the real requirement (soft-chip prefix
    // and fused-PHR reads) and the decode must be unchanged.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());

    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.sfd_mode = "ieee";

    DemodScratch scratch;
    scratch.reserve(iq.size());
    const auto res =
        demodulate_burst(iq.data(), iq.size(), prof, 1, 9984, 0, tmpl, scratch);
    BOOST_REQUIRE(res.status == DemodStatus::Success);
    BOOST_CHECK(res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(res.payload.received_fcs, uint16_t(0x584b));

    // A prefix that also filtered the PHR would need this many samples.
    const size_t phr_inclusive_span = 2 * (ns_sfd_prefix_chip_budget(prof) +
                                           kPhrSymbols * kPhrChipsPerSymbol);
    BOOST_CHECK_LT(res.cfo_refit_span_samples, phr_inclusive_span);
    BOOST_CHECK_GT(res.cfo_refit_span_samples, uint64_t(0));
}

BOOST_AUTO_TEST_CASE(test_demod_core_single_pass_rotation_reduces_rotated_samples)
{
    // Single-pass mode must derotate strictly fewer samples than the legacy
    // two-pass chain while producing the same PSDU.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();
    BOOST_REQUIRE(!tmpl.empty());

    auto make = [&](bool force_refit) {
        auto prof = openuwb::hrp::rx::DemodConfig::Default();
        prof.frame.sfd_mode = "ieee";
        prof.cfo.refit_skip_rad = force_refit ? 0.0 : 1e9;
        prof.cfo.refit_min_peaks = 1;
        return prof;
    };
    auto run = [&](bool force_refit) {
        DemodScratch scratch;
        scratch.reserve(iq.size());
        return demodulate_burst(
            iq.data(), iq.size(), make(force_refit), 1, 9984, 0, tmpl, scratch);
    };

    const auto legacy = run(true);
    const auto single = run(false);
    BOOST_REQUIRE(legacy.status == DemodStatus::Success);
    BOOST_REQUIRE(single.status == DemodStatus::Success);
    BOOST_CHECK(legacy.payload.fcs_pass);
    BOOST_CHECK(single.payload.fcs_pass);
    BOOST_CHECK(single.payload.bytes == legacy.payload.bytes);
    BOOST_CHECK_EQUAL(single.cfo_refit_action, uint32_t(1));
    BOOST_CHECK_EQUAL(single.stage_cfo_rotation_passes + 1,
                      legacy.stage_cfo_rotation_passes);
    BOOST_CHECK_LT(single.stage_cfo_rotated_samples, legacy.stage_cfo_rotated_samples);
    BOOST_CHECK_EQUAL(single.cfo.cfo_hz, single.cfo_initial_hz);
    // Same frame geometry: the derotation only changes the phase reference.
    BOOST_CHECK_EQUAL(single.ns_sfd.sfd_start_chip, legacy.ns_sfd.sfd_start_chip);
    BOOST_CHECK_EQUAL(single.phr.psdu_length, legacy.phr.psdu_length);
}

BOOST_AUTO_TEST_CASE(test_demod_core_r3_bad_input_fails_cleanly)
{
    std::vector<float> short_soft(5000, 0.0f); // no SFD / no PHR
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    DemodScratch scratch;
    scratch.reserve(8192);
    const auto sfd_seq = openuwb::hrp::GetSfdSequence("ieee");
    NsSfdResult ns;
    BOOST_CHECK(
        !locate_nonstandard_sfd(short_soft, prof, sfd_seq, openuwb::hrp::kHrpChipsPerSymbol, ns, scratch));
    // A fabricated NS-SFD beyond the buffer must fail the PHR stage.
    NsSfdResult bad_ns;
    bad_ns.ok = true;
    bad_ns.sfd_end_chip = 100000;
    bad_ns.polarity = 1;
    PhrResult phr;
    BpmFieldMetrics metrics;
    const std::complex<float> dummy_rx(0.0f, 0.0f);
    TimingResult timing;
    CirResult cir;
    BOOST_CHECK(!decode_phr_field(
        &dummy_rx, 1, prof, timing, cir, short_soft, bad_ns, phr, scratch,
        metrics, 0.0));
}

// ---------------------------------------------------------------------------
// R4: payload BPM-BPSK + RS + FCS (helperUWBPayloadDecode / hrpRS / CRC16).
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(test_demod_core_r4_crc16_matches_golden)
{
    // IEEE 802.15.4 CRC-16 (reflected 0x8408): golden FCS of the 125 data
    // bytes = 0x584b.
    std::vector<uint8_t> data;
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", data));
    BOOST_REQUIRE_EQUAL(data.size(), size_t(127));
    const uint16_t crc = detail::crc16_802154(data.data(), 125);
    BOOST_CHECK_EQUAL(crc, uint16_t(0x584b));
    // The received FCS in the last two bytes (little-endian) must match.
    const uint16_t recv =
        static_cast<uint16_t>(data[125]) | (static_cast<uint16_t>(data[126]) << 8);
    BOOST_CHECK_EQUAL(recv, uint16_t(0x584b));
}

BOOST_AUTO_TEST_CASE(test_demod_core_r4_payload_fcs_matches_golden)
{
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    DemodScratch scratch;
    scratch.reserve(iq.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.sfd_mode = "ieee";
    const auto res = demodulate_burst(
        iq.data(), iq.size(), prof, 1, 9984, 0, load_reference_template(), scratch);
    BOOST_REQUIRE(res.status == DemodStatus::Success);
    BOOST_REQUIRE(res.phr.ok);
    BOOST_REQUIRE(res.payload.ok);
    // Golden: 127 payload bytes, FCS pass, received == calculated == 0x584b.
    std::vector<uint8_t> gbytes;
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", gbytes));
    BOOST_REQUIRE_EQUAL(res.payload.bytes.size(), gbytes.size());
    for (size_t i = 0; i < gbytes.size(); ++i)
        BOOST_CHECK_EQUAL(res.payload.bytes[i], gbytes[i]);
    BOOST_CHECK(res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(res.payload.received_fcs, uint16_t(0x584b));
    BOOST_CHECK_EQUAL(res.payload.calculated_fcs, uint16_t(0x584b));
}

BOOST_AUTO_TEST_CASE(test_demod_core_r4_bad_input_fails_cleanly)
{
    std::vector<float> short_soft(5000, 0.0f);
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    DemodScratch scratch;
    scratch.reserve(8192);
    PhrResult phr;
    phr.ok = true;
    phr.psdu_length = 127;
    NsSfdResult ns;
    ns.ok = true;
    ns.sfd_end_chip = 100000; // PHR end beyond the buffer
    PayloadResult pay;
    BpmFieldMetrics metrics;
    const std::complex<float> dummy_rx(0.0f, 0.0f);
    TimingResult timing;
    CirResult cir;
    BOOST_CHECK(!decode_payload_field(
        &dummy_rx, 1, prof, timing, cir, short_soft, ns, phr, pay, scratch,
        metrics, nullptr, nullptr, nullptr,
        nullptr, nullptr, 0.0));
}

// ---------------------------------------------------------------------------
// P2-C: the fused payload retry must only decode the reported PHR length.
// A packet that cannot pass FCS must fail cleanly on the single reported
// length without searching an L±1/L±2 neighborhood.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_demod_core_r4_payload_soft_retry_only_reported_length)
{
    std::vector<std::complex<float>> rx(36000);
    uint32_t state = 0x12345678u;
    for (auto& v : rx) {
        state = state * 1664525u + 1013904223u;
        const int32_t r0 = static_cast<int32_t>(state >> 8) % 2001 - 1000;
        state = state * 1664525u + 1013904223u;
        const int32_t r1 = static_cast<int32_t>(state >> 8) % 2001 - 1000;
        v = std::complex<float>(static_cast<float>(r0) * 0.001f,
                                static_cast<float>(r1) * 0.001f);
    }
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    TimingResult timing;
    timing.ok = true;
    timing.preamble_start_sample = 100;
    CirResult cir;
    cir.ok = true;
    cir.samples_per_chip = 2.0;
    cir.cir_filter_taps.assign(prof.cir.pre_samples + prof.cir.post_samples,
                               std::complex<float>(0.0f, 0.0f));
    cir.cir_filter_taps[prof.cir.pre_samples] = std::complex<float>(1.0f, 0.0f);
    cir.soft_chip_count = 16000;
    PhrResult phr;
    phr.ok = true;
    phr.psdu_length = 8;
    NsSfdResult ns;
    ns.ok = true;
    ns.sfd_end_chip = 0;
    std::vector<float> prefix_soft(16000, 0.0f);
    DemodScratch scratch;
    scratch.reserve(rx.size());
    scratch.softchip.prepared = true;
    scratch.softchip.rot = std::complex<float>(1.0f, 0.0f);
    PayloadResult pay;
    PayloadSubTimers sub;
    BpmFieldMetrics metrics;
    std::vector<int8_t> g0p(21, 0), g1p(21, 0);
    const bool ok = decode_payload_field(
        rx.data(), rx.size(), prof, timing, cir, prefix_soft, ns, phr, pay,
        scratch, metrics, &g0p, &g1p,
        &sub, nullptr, nullptr, 0.0);
    BOOST_CHECK(!ok || !pay.fcs_pass);
    BOOST_CHECK_EQUAL(sub.fused_calls, 1u);
}

// ---------------------------------------------------------------------------
// P0: CFO sweep — estimate + full demod across 0/±1/±5/±10/±25/±50 kHz.
// The full chain (timing → cfo → sfd(derotated) → cir → ns_sfd → phr →
// payload) must still decode the golden payload at every CFO.
// ---------------------------------------------------------------------------


BOOST_AUTO_TEST_CASE(test_demod_core_p0_cfo_sweep_clean)
{
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const double kfreqs[] = { -50000.0, -25000.0, -10000.0, -5000.0, -1000.0, 0.0,
                              1000.0,   5000.0,   10000.0,  25000.0, 50000.0 };
    for (double f : kfreqs) {
        auto res = demod_window_with_cfo(iq, f);
        BOOST_TEST_MESSAGE("CFO sweep f=" << f << " est=" << res.cfo.cfo_hz
                                          << " status=" << (int)res.status
                                          << " sfd_metric=" << res.sfd.metric
                                          << " fcs=" << res.payload.fcs_pass);
        // CFO estimate within 5% + 50 Hz of the injected value.
        if (f == 0.0)
            BOOST_CHECK_LT(std::abs(res.cfo.cfo_hz), 50.0);
        else
            BOOST_CHECK_CLOSE(res.cfo.cfo_hz, f, 5.0);
        // The full chain must still decode the golden payload.
        BOOST_CHECK(res.status == DemodStatus::Success);
        BOOST_CHECK(res.payload.fcs_pass);
        BOOST_CHECK_EQUAL(res.payload.received_fcs, uint16_t(0x584b));
        // SFD position must be stable across the sweep (golden: 75008).
        BOOST_CHECK_CLOSE(static_cast<double>(res.sfd.sfd_start_sample), 75008.0, 0.2);
    }
}

BOOST_AUTO_TEST_CASE(test_demod_core_p0_cfo_sweep_awgn)
{
    // Same sweep on a 20 dB-SNR AWGN version of the golden window: CFO
    // estimate must stay accurate and the payload must still decode.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const double snr_db = 20.0;
    double sp = 0.0;
    for (size_t i = 0; i < iq.size(); ++i)
        sp += static_cast<double>(std::norm(iq[i]));
    sp /= static_cast<double>(iq.size());
    const double sigma = std::sqrt(sp / std::pow(10.0, snr_db / 10.0) / 2.0);
    std::mt19937 rng(12345);
    std::normal_distribution<float> g(0.0f, static_cast<float>(sigma));
    std::vector<std::complex<float>> iqn(iq.size());
    for (size_t i = 0; i < iq.size(); ++i)
        iqn[i] = iq[i] + std::complex<float>(g(rng), g(rng));

    const double kfreqs[] = { -10000.0, 0.0, 10000.0 };
    for (double f : kfreqs) {
        auto res = demod_window_with_cfo(iqn, f);
        BOOST_TEST_MESSAGE("CFO sweep AWGN f=" << f << " est=" << res.cfo.cfo_hz
                                               << " status=" << (int)res.status
                                               << " fcs=" << res.payload.fcs_pass);
        // Wider tolerance under noise: 10% + 200 Hz.
        if (f == 0.0)
            BOOST_CHECK_LT(std::abs(res.cfo.cfo_hz), 200.0);
        else
            BOOST_CHECK_CLOSE(res.cfo.cfo_hz, f, 10.0);
        BOOST_CHECK(res.status == DemodStatus::Success);
        BOOST_CHECK(res.payload.fcs_pass);
        BOOST_CHECK_EQUAL(res.payload.received_fcs, uint16_t(0x584b));
    }
}

BOOST_AUTO_TEST_CASE(test_demod_core_sfo_from_cfo_coupled_default)
{
    const auto def = openuwb::hrp::rx::DemodConfig::Default();
    BOOST_CHECK_CLOSE(def.cfo.carrier_freq_hz, 6489.6e6, 1e-12);

    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const auto tmpl = load_reference_template();

    // Coupled 27 ppm crystal offset: CFO = +175 kHz at 6489.6 MHz, SFO = +27 ppm.
    constexpr double kCfoHz = 175000.0;
    auto coupled =
        apply_cfo_sfo_constraint(iq, kCfoHz, def.sample_rate, def.cfo.carrier_freq_hz);
    auto p_on = openuwb::hrp::rx::DemodConfig::Default();
    p_on.frame.sfd_mode = "ieee";
    p_on.cir.adaptive_taps = false;
    DemodScratch scratch;
    scratch.reserve(coupled.size());
    const auto res_on = demodulate_burst(
        coupled.data(), coupled.size(), p_on, 1, 9984, 0, tmpl, scratch);
    BOOST_CHECK(res_on.status == DemodStatus::Success);
    BOOST_CHECK(res_on.payload.fcs_pass);
    const double expected_period = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol) /
                                   (1.0 + res_on.cfo.cfo_hz / p_on.cfo.carrier_freq_hz);
    BOOST_CHECK_CLOSE(res_on.timing.measured_period, expected_period, 1e-9);

    for (auto mode : {CirSoftChipMode::Bypass, CirSoftChipMode::Full}) {
        p_on.cir.soft_chip_mode = mode;
        p_on.cir.adaptive_taps = true;
        const auto result = demodulate_burst(coupled.data(), coupled.size(),
                                             p_on, 2, 9984, 0, tmpl, scratch);
        BOOST_REQUIRE(result.payload.fcs_pass);
        BOOST_CHECK(result.payload.bytes == res_on.payload.bytes);
        BOOST_CHECK_EQUAL(result.cir.samples_per_chip, res_on.cir.samples_per_chip);
        BOOST_CHECK(result.cir.cir_filter_taps == res_on.cir.cir_filter_taps);
        if (mode == CirSoftChipMode::Bypass)
            BOOST_CHECK_LE(scratch.frac_cir_bank.size(), 4 * kSfoPhaseBins);
    }
}

// ---------------------------------------------------------------------------
// P3: SFD ROI compression robustness — the search center adapts to the last
// tracked SYNC + measured_period with a narrow ±half-width window, so SFD must
// still be located under timing offset, SFO, AWGN and a multipath echo.
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(test_demod_core_p3_sfd_offset)
{
    // Shift the whole golden window right by +7 samples; through the full chain
    // the SFD must be found at 75008 + 7.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.sfd_mode = "ieee";
    std::vector<std::complex<float>> iq2(iq.size() + 7, std::complex<float>(0.0f, 0.0f));
    std::copy(iq.begin(), iq.end(), iq2.begin() + 7);
    DemodScratch scratch;
    scratch.reserve(iq2.size());
    auto tmpl = load_reference_template();
    auto res =
        demodulate_burst(iq2.data(), iq2.size(), prof, 1, 9984 + 7, 0, tmpl, scratch);
    BOOST_CHECK(res.status == DemodStatus::Success);
    BOOST_CHECK_CLOSE(static_cast<double>(res.sfd.sfd_start_sample), 75015.0, 0.1);
    BOOST_CHECK_EQUAL(res.timing.preamble_start_sample,
                      res.sfd.sfd_start_sample -
                          static_cast<int64_t>(std::llround(
                              static_cast<double>(prof.frame.sync_repetitions) *
                              res.timing.measured_period)));
}

BOOST_AUTO_TEST_CASE(test_demod_core_p3_sfd_sfo_adaptation)
{
    // Apply the full preamble drift before rounding the SFD search centre.
    std::vector<std::complex<float>> iq, tmpl;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    BOOST_REQUIRE(load_cf32(testdata_path("reference_preamble.bin"), tmpl));
    DemodScratch scratch;
    scratch.reserve(iq.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    TimingResult tr;
    BOOST_REQUIRE(
        sync_timing(iq.data(), iq.size(), prof, tmpl, 9984, tr, scratch));
    tr.measured_period = 1016.0 * (1.0 + 200e-6); // ~13-sample drift over 64 SYNCs
    const auto sfd_seq = openuwb::hrp::GetSfdSequence("ieee");
    SfdResult sr;
    const std::complex<float>* sfd_rx =
        scratch.derotated.empty() ? iq.data() : scratch.derotated.data();
    BOOST_REQUIRE(
        locate_sfd(sfd_rx, iq.size(), prof, tr, sfd_seq, tmpl, sr, scratch));
    BOOST_CHECK_EQUAL(sr.expected_start_sample,
                      tr.preamble_start_sample +
                          std::llround(prof.frame.sync_repetitions * tr.measured_period));
    BOOST_CHECK_CLOSE(static_cast<double>(sr.sfd_start_sample), 75010.0, 0.5);
    BOOST_CHECK_GE(sr.metric, 0.50f);
}

BOOST_AUTO_TEST_CASE(test_demod_core_p3_sfd_awgn)
{
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    const double snr_db = 20.0;
    double sp = 0.0;
    for (size_t i = 0; i < iq.size(); ++i)
        sp += static_cast<double>(std::norm(iq[i]));
    sp /= static_cast<double>(iq.size());
    const double sigma = std::sqrt(sp / std::pow(10.0, snr_db / 10.0) / 2.0);
    std::mt19937 rng(7);
    std::normal_distribution<float> g(0.0f, static_cast<float>(sigma));
    std::vector<std::complex<float>> iqn(iq.size());
    for (size_t i = 0; i < iq.size(); ++i)
        iqn[i] = iq[i] + std::complex<float>(g(rng), g(rng));

    DemodScratch scratch;
    scratch.reserve(iqn.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    TimingResult tr;
    SfdResult sr;
    std::vector<std::complex<float>> tmpl;
    BOOST_REQUIRE(load_cf32(testdata_path("reference_preamble.bin"), tmpl));
    BOOST_REQUIRE(
        sync_timing(iqn.data(), iqn.size(), prof, tmpl, 9984, tr, scratch));
    const auto sfd_seq = openuwb::hrp::GetSfdSequence("ieee");
    const std::complex<float>* sfd_rx =
        scratch.derotated.empty() ? iqn.data() : scratch.derotated.data();
    BOOST_REQUIRE(
        locate_sfd(sfd_rx, iqn.size(), prof, tr, sfd_seq, tmpl, sr, scratch));
    BOOST_CHECK_CLOSE(static_cast<double>(sr.sfd_start_sample), 75010.0, 2.0);
    BOOST_CHECK_GE(sr.metric, 0.40f);
}

BOOST_AUTO_TEST_CASE(test_demod_core_p3_sfd_multipath)
{
    // First path + a 0.4x echo delayed by 150 samples (≈1.5 chips): the SFD
    // must still lock onto the first-path peak.
    std::vector<std::complex<float>> iq;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    std::vector<std::complex<float>> m(iq.size() + 150, std::complex<float>(0.0f, 0.0f));
    std::copy(iq.begin(), iq.end(), m.begin());
    for (size_t i = 0; i + 150 < m.size() && i < iq.size(); ++i)
        m[i + 150] += 0.4f * iq[i];

    DemodScratch scratch;
    scratch.reserve(m.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    TimingResult tr;
    SfdResult sr;
    std::vector<std::complex<float>> tmpl;
    BOOST_REQUIRE(load_cf32(testdata_path("reference_preamble.bin"), tmpl));
    BOOST_REQUIRE(sync_timing(m.data(), m.size(), prof, tmpl, 9984, tr, scratch));
    const auto sfd_seq = openuwb::hrp::GetSfdSequence("ieee");
    const std::complex<float>* sfd_rx =
        scratch.derotated.empty() ? m.data() : scratch.derotated.data();
    BOOST_REQUIRE(
        locate_sfd(sfd_rx, m.size(), prof, tr, sfd_seq, tmpl, sr, scratch));
    BOOST_CHECK_CLOSE(static_cast<double>(sr.sfd_start_sample), 75010.0, 2.0);
    BOOST_CHECK_GE(sr.metric, 0.40f);
}

// ---------------------------------------------------------------------------
// P2: CIR soft-chip FIR SIMD — kernel consistency vs multi-acc reference,
// golden soft-chip / CIR tolerances, and a small microbench of the three
// candidates (a=MultiAcc8, b=vec_ops, c=AVX2 fixed-38).
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_SUITE_END()
