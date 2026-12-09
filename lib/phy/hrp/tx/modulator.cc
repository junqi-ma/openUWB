/*
 * openuwb::hrp::tx implementation: the STS DRBG table and the pulse-shaping
 * lookup tables (kStsDrbgBprf, kPulse48), the RS/PHR/convolution/placement
 * helpers and all modulator entry points.  These bodies were moved out of
 * include/openuwb/phy/hrp/tx/modulator.h; the header now declares the
 * public API and structs.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/phy/hrp/tx/modulator.h>

#include <openuwb/phy/hrp/common/frame_params.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include "openuwb/dsp/vec_ops.h"
#include "modulator_internal.h"
// Stage C1 split of modulator.cc (zero semantic change): see modulator_internal.h.
namespace openuwb {
namespace hrp { namespace tx {
constexpr float kPulse48[kPulseTaps] = {
    1.661402360e-02f,  6.645609438e-02f,  9.160924703e-02f,  3.415651619e-02f,
    -2.820419334e-02f, -1.777498424e-02f,  1.208979171e-02f,  8.035786450e-03f,
    -5.377765745e-03f, -3.591632470e-03f,  2.400185680e-03f,  1.603686251e-03f,
    -1.071562059e-03f, -7.159923553e-04f,  4.784113553e-04f,  3.196640464e-04f,
    -2.135928808e-04f, -1.427182142e-04f,  9.536153084e-05f,  6.371849304e-05f,
    -4.257548426e-05f, -2.844783739e-05f,  1.900822826e-05f,  1.270086977e-05f,
    -8.486479601e-06f, -5.670523933e-06f,  3.788995400e-06f,  2.531475729e-06f,
    -1.691563853e-06f, -1.130281248e-06f,  7.552291663e-07f,  5.046135243e-07f,
    -3.372759068e-07f, -2.249929452e-07f,  1.505134719e-07f,  1.006561163e-07f,
    -6.698117261e-08f, -4.486743066e-08f,  3.000025472e-08f,  1.999612564e-08f,
    -1.334855870e-08f, -9.090527442e-09f,  5.908431078e-09f,  4.061501357e-09f,
    -2.305225122e-09f, -1.765908753e-09f,  1.236934999e-09f,  7.909589650e-10f,
};

namespace {

size_t pulse_n_taps(const PulseSpec& spec)
{
    switch (spec.shape) {
    case PulseShape::Gaussian:
        return kGaussianPulseTaps;
    case PulseShape::Blackman:
        return kBlackmanPulseTaps;
    case PulseShape::External:
        return spec.external_n_taps;
    default:
        return kPulseTaps;
    }
}

size_t pulse_center_tap(const PulseSpec& spec)
{
    switch (spec.shape) {
    case PulseShape::Gaussian:
        return kGaussianPulseCenter;
    case PulseShape::Blackman:
        return kBlackmanPulseCenter;
    case PulseShape::External:
        return spec.external_center;
    default:
        return 2;
    }
}

bool pulse_spec_valid(const PulseSpec& spec)
{
    switch (spec.shape) {
    case PulseShape::Gaussian:
        return std::isfinite(spec.gaussian_sigma_ns) &&
               spec.gaussian_sigma_ns > 0.f;
    case PulseShape::Blackman:
        return std::isfinite(spec.blackman_bw_mhz) &&
               spec.blackman_bw_mhz > 0.f &&
               spec.blackman_bw_mhz < 499.2f; // work-grid Nyquist, MHz
    case PulseShape::External:
        return spec.external_n_taps >= 2 &&
               spec.external_n_taps <= kMaxExternalPulseTaps;
    default:
        return true;
    }
}

} // namespace

std::vector<float> make_pulse_taps(const PulseSpec& spec)
{
    if (!pulse_spec_valid(spec))
        return {};
    if (spec.shape == PulseShape::Legacy)
        return std::vector<float>(kPulse48, kPulse48 + kPulseTaps);
    if (spec.shape == PulseShape::External)
        return {};
    const double rate = support::kWorkRate998p4MHz;
    const double dt = 1.0 / rate;
    const size_t n = pulse_n_taps(spec);
    const size_t center = pulse_center_tap(spec);
    std::vector<float> taps(n, 0.f);
    if (spec.shape == PulseShape::Gaussian) {
        const double sigma = spec.gaussian_sigma_ns * 1e-9;
        for (size_t i = 0; i < n; ++i) {
            const double x = (static_cast<double>(i) -
                              static_cast<double>(center)) * dt / sigma;
            taps[i] = static_cast<float>(std::exp(-0.5 * x * x));
        }
        return taps;
    }
    const double B = spec.blackman_bw_mhz * 1e6;
    auto sinc = [](double v) {
        if (v == 0.0)
            return 1.0;
        const double p = M_PI * v;
        return std::sin(p) / p;
    };
    double peak = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double t = (static_cast<double>(i) -
                          static_cast<double>(center)) * dt;
        const double x = 2.0 * B * t;
        const double h = 2.0 * B *
                         (0.42 * sinc(x) +
                          0.25 * (sinc(x - 0.5) + sinc(x + 0.5)) +
                          0.04 * (sinc(x - 1.0) + sinc(x + 1.0)));
        taps[i] = static_cast<float>(h);
        peak = std::max(peak, std::fabs(h));
    }
    if (peak > 0.0) {
        for (auto& v : taps)
            v = static_cast<float>(v / peak);
    }
    return taps;
}

bool ensure_pulse(const ModConfig& cfg, ModScratch& scratch)
{
    const PulseSpec& spec = cfg.pulse;
    if (!pulse_spec_valid(spec)) {
        scratch.pulse_valid = false;
        return false;
    }
    if (spec.shape == PulseShape::External) {
        const float* src = cfg.external_taps.data();
        if (cfg.external_taps.size() != spec.external_n_taps || !src)
            return false;
        if (scratch.pulse_valid && scratch.pulse_spec.shape == spec.shape &&
            scratch.external_src == src)
            return true;
        scratch.pulse_taps = cfg.external_taps;
        scratch.pulse_spec = spec;
        scratch.external_src = src;
        scratch.pulse_valid = true;
        ++scratch.pulse_generation;
        return true;
    }
    if (scratch.pulse_valid && scratch.pulse_spec.shape == spec.shape &&
        scratch.pulse_spec.gaussian_sigma_ns == spec.gaussian_sigma_ns &&
        scratch.pulse_spec.blackman_bw_mhz == spec.blackman_bw_mhz)
        return true;
    if (spec.shape == PulseShape::Legacy) {
        scratch.pulse_taps.clear();
        scratch.external_src = nullptr;
        scratch.pulse_spec = spec;
        scratch.pulse_valid = true;
        ++scratch.pulse_generation;
        return true;
    }
    std::vector<float> taps = make_pulse_taps(spec);
    if (taps.empty()) {
        scratch.pulse_valid = false;
        return false;
    }
    scratch.pulse_taps.swap(taps);
    scratch.external_src = nullptr;
    scratch.pulse_spec = spec;
    scratch.pulse_valid = true;
    ++scratch.pulse_generation;
    return true;
}

namespace {
size_t payload_bpm_symbols(size_t psdu_bytes)
{
    if (psdu_bytes == 0)
        return 0;
    const size_t psdu_bits = psdu_bytes * 8;
    const size_t num_blocks = (psdu_bits + 329) / 330;
    return psdu_bits + 48 * num_blocks;
}
} // namespace

size_t packet_samples_998p4(size_t sync_repetitions,
                            size_t n_sfd,
                            size_t psdu_bytes,
                            bool insert_sts,
                            const PulseSpec* pulse)
{
    const size_t nsym = payload_bpm_symbols(psdu_bytes);
    const size_t sts = insert_sts ? kStsSamplesBprf : 0;
    size_t n = sync_repetitions * openuwb::hrp::kHrpSamplesPerSymbol +
               n_sfd * openuwb::hrp::kHrpSamplesPerSymbol + sts +
               kPhrSymbols * kPhrChipsPerSymbol * openuwb::hrp::kHrpSamplesPerChip +
               nsym * kPayloadChipsPerSymbol * openuwb::hrp::kHrpSamplesPerChip;
    if (pulse)
        n += detail::pulse_tail_extra(*pulse);
    return n;
}

namespace {

bool sfd_mode_is_4z(const char* sfd_mode)
{
    if (!sfd_mode)
        return false;
    return std::strcmp(sfd_mode, "4z1") == 0 ||
           std::strcmp(sfd_mode, "4z2") == 0 ||
           std::strcmp(sfd_mode, "4z3") == 0 ||
           std::strcmp(sfd_mode, "4z4") == 0;
}

} // namespace

namespace detail {
size_t pulse_tail_extra(const PulseSpec& spec)
{
    if (spec.shape == PulseShape::Legacy)
        return 0;
    return pulse_n_taps(spec) - openuwb::hrp::kHrpSamplesPerChip;
}

using hrp::codec::fill_bprf_spread;

// Grow `buf` to at least `min_len` (never below its existing capacity) and
// regenerate the whole BPRF spreading sequence into it.  Filling the complete
// buffer matches the historical single-buffer behaviour, where consumers may
// index anywhere below spread.size().
bool fill_spread_buffer(std::vector<int8_t>& buf,
                        size_t code_index,
                        size_t min_len)
{
    const size_t target_len = std::max(buf.capacity(), min_len);
    if (buf.size() < target_len)
        buf.resize(target_len);
    return fill_bprf_spread(buf.data(), buf.size(), code_index, 0);
}

void swap_pn_active(ModScratch& scratch, PnCacheEntry& slot)
{
    std::swap(scratch.spread, slot.spread);
    std::swap(scratch.pn_code_index, slot.code_index);
    std::swap(scratch.pn_valid, slot.valid);
}

bool ensure_pn(ModScratch& scratch, size_t code_index, size_t min_len)
{
    if (scratch.pn_valid && scratch.pn_code_index == code_index &&
        scratch.spread.size() >= min_len) {
        return true;
    }

    if (code_index >= 9 && code_index <= 12) {
        // Cache hit: the active entry or a self-describing slot already holds
        // the sequence.  The direct slot (code - 9) is the common case; after
        // a swap the entry metadata identifies its new slot.  Swapping the
        // whole vector + metadata keeps the previous active sequence cached
        // instead of copying or evicting it.
        const size_t direct = code_index - 9;
        auto try_slot = [&](size_t i) {
            PnCacheEntry& slot = scratch.pn_slots[i];
            if (slot.valid && slot.code_index == code_index &&
                slot.spread.size() >= min_len) {
                swap_pn_active(scratch, slot);
                return true;
            }
            return false;
        };
        if (try_slot(direct))
            return true;
        for (size_t i = 0; i < kPnCacheSlots; ++i)
            if (i != direct && try_slot(i))
                return true;

        // Miss while the active entry is invalid: generate in place so the
        // reserved scratch buffer keeps its capacity.
        if (!scratch.pn_valid) {
            if (!fill_spread_buffer(scratch.spread, code_index, min_len)) {
                scratch.pn_valid = false;
                scratch.pn_code_index = 0;
                return false;
            }
            scratch.pn_code_index = code_index;
            scratch.pn_valid = true;
            return true;
        }

        // Miss with a live active sequence: generate into a spare slot, then
        // swap it into the active position.  Four supported codes plus the
        // active buffer guarantee a spare slot, so steady-state code hopping
        // neither regenerates nor evicts.
        size_t victim = kPnCacheSlots;
        if (!scratch.pn_slots[direct].valid)
            victim = direct;
        else
            for (size_t i = 0; i < kPnCacheSlots; ++i)
                if (!scratch.pn_slots[i].valid) {
                    victim = i;
                    break;
                }
        if (victim == kPnCacheSlots)
            victim = direct; // unreachable for codes 9..12

        PnCacheEntry& slot = scratch.pn_slots[victim];
        const size_t target_len =
            std::max(std::max(slot.spread.capacity(), min_len),
                     scratch.spread.capacity());
        if (!fill_spread_buffer(slot.spread, code_index, target_len)) {
            slot.valid = false;
            return false;
        }
        slot.code_index = code_index;
        slot.valid = true;
        swap_pn_active(scratch, slot);
        return true;
    }

    // Codes outside 9..12 keep the original single-buffer behaviour.
    if (!fill_spread_buffer(scratch.spread, code_index, min_len)) {
        scratch.pn_valid = false;
        scratch.pn_code_index = 0;
        return false;
    }
    scratch.pn_code_index = code_index;
    scratch.pn_valid = true;
    return true;
}

bool modulate_waveform_impl(const uint8_t* psdu,
                         size_t psdu_len,
                         const ModConfig& cfg,
                         ModScratch& scratch,
                         std::complex<float>* out,
                         size_t out_cap,
                         size_t& out_n,
                         bool unit_real)
{
    out_n = 0;
    if ((!out && !unit_real) || (psdu_len > 0 && !psdu))
        return false;
    if (psdu_len > hrp::kMaxPsduBytes)
        return false;
    if (!hrp::is_valid_hrp_code_index(cfg.code_index))
        return false;
    if (!hrp::sync_reps_supported(cfg.sync_repetitions))
        return false;
    if (cfg.insert_sts && !sfd_mode_is_4z(cfg.sfd_mode))
        return false;
    if (!(cfg.peak_amplitude > 0.f) || !std::isfinite(cfg.peak_amplitude))
        return false;
    if (!pulse_spec_valid(cfg.pulse))
        return false;
    // The real-only SIC path is valid only for unit impulses.  Its absolute
    // receive amplitude and pulse shaping already live in the estimated CIR.
    if (unit_real && (cfg.peak_amplitude != 1.f ||
        cfg.pulse.shape != PulseShape::External ||
        cfg.pulse.external_n_taps != 2 || cfg.external_taps.size() != 2 ||
        cfg.external_taps[0] != 1.f || cfg.external_taps[1] != 0.f))
        return false;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0)
        return false;

    if (!ensure_pulse(cfg, scratch))
        return false;
    const float* taps = scratch.pulse_data();
    const size_t n_taps = scratch.pulse_len();

    CodedGeometry g;
    if (!encode_hrp_packet(psdu, psdu_len, cfg, scratch, sfd, n_sfd, g))
        return false;
    const size_t n_out = g.n_out;
    if (n_out > out_cap)
        return false;
    const size_t nsym = g.nsym;

    if (!detail::ensure_prefix(cfg, sfd, n_sfd, scratch, taps, n_taps))
        return false;
    const size_t prefix_n =
        std::min(scratch.prefix.n_samples, n_out);
    if (prefix_n == 0)
        return false;

    if (scratch.iq_re.size() < n_out)
        scratch.iq_re.resize(n_out);
    float* y = scratch.iq_re.data();
    std::memcpy(y, scratch.prefix.samples.data(), prefix_n * sizeof(float));
    if (prefix_n < n_out)
        std::memset(y + prefix_n, 0, (n_out - prefix_n) * sizeof(float));

    const size_t n_pay_spread = (nsym > 0) ? (kPayloadChipsPerBurst * nsym) : 0;
    const size_t total_spread_needed = kPayloadScramblerOffset + n_pay_spread;
    if (!detail::ensure_pn(scratch, cfg.code_index, total_spread_needed))
        return false;
    detail::bpm_add_pulses(y, n_out, g.phr_chip0, kPhrSymbols,
                           kPhrChipsPerBurst, kPhrChipsPerSymbol,
                           scratch.spread.data(), scratch.g0.data(),
                           scratch.g1.data(), taps, n_taps);
    if (nsym > 0) {
        detail::bpm_add_pulses(y, n_out, g.phr_chip0 + g.phr_chips, nsym,
                               kPayloadChipsPerBurst, kPayloadChipsPerSymbol,
                               scratch.spread.data() + kPayloadScramblerOffset,
                               scratch.g0.data() + kPhrSymbols,
                               scratch.g1.data() + kPhrSymbols, taps, n_taps);
    }

    if (unit_real) {
        // BPRF places one +/-1 impulse per selected chip, without overlap.
        // Keep the real scratch buffer; no peak scan, normalization or IQ
        // interleave. The caller consumes iq_re[0:out_n] directly.
        out_n = n_out;
        return true;
    }

    const float peak = detail::abs_peak(y, n_out);
    if (!(peak > 0.f))
        return false;
    const float scale = cfg.peak_amplitude / peak;
    dsp::scale_f32(y, y, scale, n_out);
    for (size_t i = 0; i < n_out; ++i)
        out[i] = {y[i], 0.0f};
    out_n = n_out;
    return true;
}

bool encode_split_events_impl(const uint8_t* psdu,
                                      size_t psdu_len,
                                      const ModConfig& cfg,
                                      ModScratch& scratch,
                                      size_t sample_cap,
                                      SplitPulseEvents& out,
                                      bool unit_impulse_only)
{
    out = SplitPulseEvents{};
    scratch.dynamic_count = 0;
    if (psdu_len > 0 && !psdu)
        return false;
    if (psdu_len > hrp::kMaxPsduBytes)
        return false;
    if (!hrp::is_valid_hrp_code_index(cfg.code_index))
        return false;
    if (!hrp::sync_reps_supported(cfg.sync_repetitions))
        return false;
    if (cfg.insert_sts && !sfd_mode_is_4z(cfg.sfd_mode))
        return false;
    if (!(cfg.peak_amplitude > 0.f) || !std::isfinite(cfg.peak_amplitude))
        return false;
    if (!pulse_spec_valid(cfg.pulse))
        return false;
    // The SIC sparse event list is the unit-impulse representation only.  Any
    // transmit shaping belongs to the estimated CIR, not to remodulation.
    // The full-TX path (encode_pulse_events with ImpulseMode::Shaped) skips
    // this restriction; its event list is shaped later by the synthesizer.
    if (unit_impulse_only &&
        (cfg.peak_amplitude != 1.f ||
         cfg.pulse.shape != PulseShape::External ||
         cfg.pulse.external_n_taps != 2 || cfg.external_taps.size() != 2 ||
         cfg.external_taps[0] != 1.f || cfg.external_taps[1] != 0.f))
        return false;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0)
        return false;
    if (!ensure_pulse(cfg, scratch))
        return false;

    CodedGeometry g;
    if (!encode_hrp_packet(psdu, psdu_len, cfg, scratch, sfd, n_sfd, g))
        return false;
    if (g.n_out > sample_cap || g.n_out > kMaxHrpTxSamples)
        return false;
    if (!ensure_prefix_events(cfg, sfd, n_sfd, scratch))
        return false;
    if (scratch.prefix.event_count == 0)
        return false;

    const size_t phr_events = kPhrSymbols * kPhrChipsPerBurst;
    const size_t pay_events = g.nsym * kPayloadChipsPerBurst;
    const size_t total_dynamic = phr_events + pay_events;
    if (total_dynamic > scratch.dynamic_events.capacity())
        return false;

    // PHR: same BPM hop/half/polarity placement as the waveform path.  The
    // capacity and packet-span checks above make the per-pulse checks
    // redundant on this hot path.
    const size_t n_pay_spread =
        (g.nsym > 0) ? (kPayloadChipsPerBurst * g.nsym) : 0;
    const size_t total_spread_needed = kPayloadScramblerOffset + n_pay_spread;
    if (!ensure_pn(scratch, cfg.code_index, total_spread_needed))
        return false;

    scratch.dynamic_events.resize(total_dynamic);
    PulseEvent* const dynamic = scratch.dynamic_events.data();
    size_t idx = 0;
    bpm_add_pulse_events_unchecked(dynamic, idx, g.phr_chip0, kPhrSymbols,
                                   kPhrChipsPerBurst, kPhrChipsPerSymbol,
                                   scratch.spread.data(),
                                   scratch.g0.data(), scratch.g1.data());
    if (g.nsym > 0) {
        bpm_add_pulse_events_unchecked(
            dynamic, idx, g.phr_chip0 + g.phr_chips, g.nsym,
            kPayloadChipsPerBurst, kPayloadChipsPerSymbol,
            scratch.spread.data() + kPayloadScramblerOffset,
            scratch.g0.data() + kPhrSymbols,
            scratch.g1.data() + kPhrSymbols);
    }
    if (idx != total_dynamic) {
        scratch.dynamic_count = 0;
        return false;
    }
    scratch.dynamic_count = idx;

    if (scratch.prefix.generation_token == 0) {
        out = SplitPulseEvents{};
        return false;
    }
    out.prefix_events = scratch.prefix.events.data();
    out.prefix_count = scratch.prefix.event_count;
    out.dynamic_events = dynamic;
    out.dynamic_count = idx;
    out.packet_samples = g.n_out;
    out.prefix_generation = scratch.prefix.generation_token;
    return true;
}

bool encode_events_impl(const uint8_t* psdu,
                                     size_t psdu_len,
                                     const ModConfig& cfg,
                                     ModScratch& scratch,
                                     size_t sample_cap,
                                     PulseEventList& out,
                                     bool unit_impulse_only,
                                     size_t* prefix_event_count_out)
{
    out = PulseEventList{};
    scratch.pulse_count = 0;
    scratch.pulse_packet_samples = 0;
    if (prefix_event_count_out)
        *prefix_event_count_out = 0;

    SplitPulseEvents split;
    if (!encode_split_events_impl(psdu, psdu_len, cfg, scratch,
                                          sample_cap, split,
                                          unit_impulse_only))
        return false;

    const size_t total_events = split.prefix_count + split.dynamic_count;
    if (total_events > scratch.pulse_events.capacity())
        return false;

    // Combined compatibility view: prefix events first, then the dynamic
    // PHR/payload tail, exactly as the historical single-buffer path.
    scratch.pulse_events.resize(total_events);
    PulseEvent* const events = scratch.pulse_events.data();
    if (split.prefix_count)
        std::memcpy(events, split.prefix_events,
                    split.prefix_count * sizeof(PulseEvent));
    if (split.dynamic_count)
        std::memcpy(events + split.prefix_count, split.dynamic_events,
                    split.dynamic_count * sizeof(PulseEvent));

    scratch.pulse_count = total_events;
    scratch.pulse_packet_samples = split.packet_samples;
    out.events = events;
    out.count = total_events;
    out.packet_samples = split.packet_samples;
    if (prefix_event_count_out)
        *prefix_event_count_out = split.prefix_count;
    return true;
}

} // namespace detail

bool modulate_waveform(const uint8_t* psdu, size_t psdu_len,
                       const ModConfig& cfg, ModScratch& scratch,
                       std::complex<float>* out, size_t out_cap, size_t& out_n,
                       ImpulseMode mode)
{
    return detail::modulate_waveform_impl(psdu, psdu_len, cfg, scratch,
                                     out, out_cap, out_n,
                                     mode == ImpulseMode::UnitImpulse);
}

bool encode_pulse_events(const uint8_t* psdu,
                         size_t psdu_len,
                         const ModConfig& cfg,
                         ModScratch& scratch,
                         size_t sample_cap,
                         PulseEventList& out,
                         ImpulseMode mode,
                         size_t* prefix_event_count_out)
{
    return detail::encode_events_impl(psdu, psdu_len, cfg, scratch,
                                            sample_cap, out,
                                            mode == ImpulseMode::UnitImpulse,
                                            prefix_event_count_out);
}

bool encode_split_pulse_events(const uint8_t* psdu,
                               size_t psdu_len,
                               const ModConfig& cfg,
                               ModScratch& scratch,
                               size_t sample_cap,
                               SplitPulseEvents& out,
                               ImpulseMode mode)
{
    return detail::encode_split_events_impl(
        psdu, psdu_len, cfg, scratch, sample_cap, out,
        mode == ImpulseMode::UnitImpulse);
}

bool encode_prefix_events(const ModConfig& cfg,
                          ModScratch& scratch,
                          size_t sample_cap,
                          PulseEventList& out,
                          ImpulseMode mode)
{
    out = PulseEventList{};
    if (cfg.code_index < 9 || cfg.code_index > 12)
        return false;
    if (cfg.sync_repetitions == 0)
        return false;
    if (mode == ImpulseMode::UnitImpulse &&
        (cfg.peak_amplitude != 1.f ||
         cfg.pulse.shape != PulseShape::External ||
         cfg.pulse.external_n_taps != 2 || cfg.external_taps.size() != 2 ||
         cfg.external_taps[0] != 1.f || cfg.external_taps[1] != 0.f))
        return false;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd))
        return false;

    if (!ensure_pulse(cfg, scratch))
        return false;
    if (!detail::ensure_prefix_events(cfg, sfd, n_sfd, scratch))
        return false;

    const size_t sync_chips =
        cfg.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sfd_chips = n_sfd * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sts_chips = cfg.insert_sts ? kStsChipsBprf : 0;
    const size_t prefix_samples =
        (sync_chips + sfd_chips + sts_chips) * openuwb::hrp::kHrpSamplesPerChip;
    if (prefix_samples == 0 || prefix_samples > sample_cap ||
        prefix_samples > kMaxHrpTxSamples)
        return false;
    // The event list must fit strictly inside the declared span.
    if (scratch.prefix.event_count == 0 ||
        scratch.prefix.events[scratch.prefix.event_count - 1].sample_offset >=
            prefix_samples)
        return false;

    out.events = scratch.prefix.events.data();
    out.count = scratch.prefix.event_count;
    out.packet_samples = prefix_samples;
    return true;
}

bool modulate_prefix_waveform(const ModConfig& cfg,
                                     ModScratch& scratch,
                                     std::complex<float>* out,
                                     size_t out_cap,
                                     size_t& out_n)
{
    out_n = 0;
    if (!out || cfg.code_index < 9 || cfg.code_index > 12 || cfg.sync_repetitions == 0)
        return false;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd))
        return false;

    if (!ensure_pulse(cfg, scratch))
        return false;
    if (!detail::ensure_prefix(cfg, sfd, n_sfd, scratch, scratch.pulse_data(), scratch.pulse_len()))
        return false;

    const size_t prefix_samples = scratch.prefix.n_samples;
    if (prefix_samples > out_cap)
        return false;

    const float* const re = scratch.prefix.samples.data();
    for (size_t i = 0; i < prefix_samples; ++i) {
        out[i] = std::complex<float>(re[i], 0.f);
    }
    out_n = prefix_samples;
    return true;
}

// ---- ModScratch members ----

const float* ModScratch::pulse_data() const
{
    return pulse_taps.empty() ? kPulse48 : pulse_taps.data();
}

size_t ModScratch::pulse_len() const
{
    return pulse_taps.empty() ? kPulseTaps : pulse_taps.size();
}

void ModScratch::invalidate_pn()
{
    pn_valid = false;
    pn_code_index = 0;
    for (size_t i = 0; i < kPnCacheSlots; ++i) {
        pn_slots[i].valid = false;
        pn_slots[i].code_index = 0;
    }
}

void ModScratch::reserve(size_t max_psdu_bytes, size_t max_samples)
{
    const size_t max_bits = max_psdu_bytes * 8;
    const size_t max_blocks = (max_bits + 329) / 330;
    const size_t max_nsym = max_bits + 48 * max_blocks;
    const size_t max_conv = 19 + max_nsym + 2;
    psdu_bits.reserve(max_bits);
    rs_cw.reserve(max_nsym);
    conv_in.reserve(max_conv);
    coded.reserve(2 * max_conv);
    phr19.reserve(19);
    g0.reserve(max_conv);
    g1.reserve(max_conv);
    const size_t max_spread =
        kPayloadScramblerOffset + kPayloadChipsPerBurst * max_nsym;
    spread.reserve(max_spread);
    spread.resize(max_spread);
    pn_code_index = 0;
    pn_valid = false;
    // PN slots stay lazily allocated: a code only pays for its buffer the
    // first time it is used, then the buffer is reused by the swap cache.
    for (size_t i = 0; i < kPnCacheSlots; ++i) {
        pn_slots[i].code_index = 0;
        pn_slots[i].valid = false;
    }
    iq_re.reserve(max_samples);
    prefix.samples.reserve(max_samples);
    const size_t max_events =
        max_samples / openuwb::hrp::kHrpSamplesPerChip + 2;
    pulse_events.reserve(max_events);
    dynamic_events.reserve(max_events);
    dynamic_count = 0;
    prefix.events.reserve(max_events);
    // The LRU slots are self-describing; only their metadata is reset here.
    // Their event buffers keep their capacity and are warmed lazily on the
    // first use of a distinct prefix.
    for (size_t i = 0; i < kPrefixCacheSlots; ++i) {
        PrefixCache& slot = prefix_slots[i];
        slot.valid = false;
        slot.events_valid = false;
        slot.event_count = 0;
        slot.last_used_seq = 0;
        slot.generation_token = 0;
    }
}

} } // namespace hrp::tx
} // namespace openuwb
