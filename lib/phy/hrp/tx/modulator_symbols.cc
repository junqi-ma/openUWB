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
constexpr uint8_t kStsDrbgBprf[32][16] = {
    { 246, 130, 32, 6, 84, 10, 193, 14, 222, 60, 34, 239, 74, 8, 201, 56 },
    { 108, 57, 171, 188, 232, 141, 62, 232, 193, 230, 253, 121, 118, 172, 104,
      175 },
    { 122, 154, 133, 112, 205, 186, 107, 200, 197, 55, 97, 150, 231, 141, 31,
      50 },
    { 150, 62, 123, 13, 235, 203, 184, 107, 166, 19, 67, 58, 189, 1, 244, 61 },
    { 212, 0, 90, 50, 99, 240, 152, 200, 159, 38, 90, 222, 75, 148, 29, 228 },
    { 90, 167, 133, 60, 84, 36, 46, 224, 170, 222, 204, 96, 239, 63, 92, 212 },
    { 169, 115, 125, 184, 23, 32, 237, 112, 201, 127, 187, 122, 112, 162, 50,
      20 },
    { 35, 29, 125, 227, 71, 172, 249, 248, 165, 154, 238, 90, 135, 130, 57, 31 },
    { 228, 68, 154, 177, 255, 26, 149, 216, 179, 44, 125, 167, 16, 253, 220,
      206 },
    { 74, 184, 231, 45, 59, 159, 136, 60, 9, 157, 127, 64, 42, 80, 233, 110 },
    { 163, 5, 144, 202, 49, 4, 183, 174, 69, 179, 59, 239, 126, 105, 110, 46 },
    { 91, 221, 100, 141, 237, 1, 229, 48, 108, 52, 106, 209, 46, 144, 238, 58 },
    { 234, 48, 171, 85, 225, 129, 28, 68, 177, 239, 162, 38, 111, 227, 179,
      130 },
    { 158, 109, 17, 7, 68, 98, 35, 62, 47, 70, 191, 129, 139, 58, 0, 197 },
    { 29, 51, 180, 85, 90, 119, 245, 230, 56, 9, 2, 168, 175, 172, 42, 137 },
    { 99, 99, 42, 255, 14, 12, 14, 33, 240, 59, 0, 114, 250, 39, 186, 102 },
    { 19, 84, 60, 146, 243, 103, 46, 61, 66, 102, 66, 48, 91, 129, 169, 193 },
    { 225, 124, 31, 102, 52, 216, 21, 106, 186, 223, 127, 200, 220, 240, 192,
      97 },
    { 24, 208, 190, 73, 150, 86, 159, 91, 184, 47, 74, 88, 121, 102, 167, 56 },
    { 152, 125, 127, 199, 120, 29, 81, 125, 234, 207, 232, 73, 144, 203, 195,
      114 },
    { 66, 147, 77, 120, 113, 0, 35, 79, 56, 138, 100, 93, 113, 255, 249, 55 },
    { 54, 251, 179, 165, 151, 76, 3, 25, 181, 117, 83, 167, 78, 0, 72, 162 },
    { 244, 31, 125, 33, 235, 62, 72, 136, 121, 126, 66, 39, 200, 116, 94, 171 },
    { 28, 68, 76, 98, 75, 181, 160, 233, 112, 182, 65, 181, 176, 81, 190, 157 },
    { 173, 176, 206, 16, 145, 222, 29, 143, 132, 80, 227, 18, 93, 199, 154,
      209 },
    { 103, 167, 25, 72, 231, 169, 236, 248, 242, 203, 234, 197, 0, 248, 19,
      161 },
    { 164, 187, 97, 96, 215, 219, 31, 138, 34, 124, 63, 133, 217, 139, 190, 58 },
    { 213, 73, 197, 21, 107, 247, 102, 242, 25, 19, 103, 174, 247, 255, 84, 22 },
    { 5, 121, 59, 67, 35, 228, 84, 142, 210, 216, 113, 164, 11, 61, 0, 229 },
    { 182, 140, 16, 206, 6, 151, 2, 4, 195, 222, 7, 94, 213, 241, 80, 29 },
    { 112, 147, 118, 127, 190, 103, 239, 77, 138, 125, 140, 187, 128, 118, 162,
      205 },
    { 143, 84, 231, 164, 23, 232, 219, 76, 162, 19, 163, 239, 164, 45, 253, 17 },
};

namespace detail {
void bpm_place(float* chips,
                      size_t nsym,
                      size_t cpb,
                      size_t cps,
                      const int8_t* spread,
                      const int8_t* g0,
                      const int8_t* g1)
{
    const size_t total = nsym * cps;
    std::fill(chips, chips + total, 0.f);
    for (size_t s = 0; s < nsym; ++s) {
        const int8_t* sp = spread + s * cpb;
        const size_t hop = (sp[0] < 0) ? 1u : 0u;
        const size_t half = (g0[s] & 1) ? (cps / 2) : 0u;
        const size_t pos = s * cps + half + hop * cpb;
        const float pol = (g1[s] & 1) ? -1.f : 1.f;
        for (size_t c = 0; c < cpb; ++c)
            chips[pos + c] = pol * static_cast<float>(sp[c]);
    }
}

void fill_sts_bprf(float* chips)
{
    std::fill(chips, chips + kStsChipsBprf, 0.f);
    size_t off = kStsGapChips;
    for (size_t blk = 0; blk < kStsDrbgBlocksBprf; ++blk) {
        for (size_t byte = 0; byte < 16; ++byte) {
            const uint8_t v = kStsDrbgBprf[blk][byte];
            for (int b = 7; b >= 0; --b) {
                const int bit = (v >> b) & 1;
                chips[off] = bit ? -1.f : 1.f;
                off += kStsSpreadingBprf;
            }
        }
    }
}

void add_shaped_chip(float* y,
                            size_t n_out,
                            size_t chip,
                            float amp,
                            const float* taps,
                            size_t n_taps)
{
    const size_t n0 = chip * openuwb::hrp::kHrpSamplesPerChip;
    if (n0 >= n_out || amp == 0.f)
        return;
    const size_t nmax = std::min(n_out, n0 + n_taps);
    float* dst = y + n0;
    for (size_t k = 0; k < nmax - n0; ++k)
        dst[k] += amp * taps[k];
}

bool sfd_lookup(const char* mode, const int8_t*& data, size_t& n)
{
    if (!mode)
        return false;
    if (std::strcmp(mode, "ieee") == 0) {
        data = openuwb::hrp::kSfdIeee.data();
        n = openuwb::hrp::kSfdIeee.size();
        return true;
    }
    if (std::strcmp(mode, "decawave") == 0) {
        data = openuwb::hrp::kSfdDecawave.data();
        n = openuwb::hrp::kSfdDecawave.size();
        return true;
    }
    if (std::strcmp(mode, "4z1") == 0) {
        data = openuwb::hrp::kSfd4z1.data();
        n = openuwb::hrp::kSfd4z1.size();
        return true;
    }
    if (std::strcmp(mode, "4z2") == 0) {
        data = openuwb::hrp::kSfd4z2.data();
        n = openuwb::hrp::kSfd4z2.size();
        return true;
    }
    if (std::strcmp(mode, "4z3") == 0) {
        data = openuwb::hrp::kSfd4z3.data();
        n = openuwb::hrp::kSfd4z3.size();
        return true;
    }
    if (std::strcmp(mode, "4z4") == 0) {
        data = openuwb::hrp::kSfd4z4.data();
        n = openuwb::hrp::kSfd4z4.size();
        return true;
    }
    return false;
}

void copy_sfd_key(char* dst, size_t dst_n, const char* src)
{
    if (dst_n == 0)
        return;
    if (!src) {
        dst[0] = 0;
        return;
    }
    size_t n = std::strlen(src);
    if (n >= dst_n)
        n = dst_n - 1;
    std::memcpy(dst, src, n);
    dst[n] = 0;
}

void add_sts_pulses(float* y,
                           size_t n_out,
                           size_t chip0,
                           const float* taps,
                           size_t n_taps)
{
    size_t off = chip0 + kStsGapChips;
    for (size_t blk = 0; blk < kStsDrbgBlocksBprf; ++blk) {
        for (size_t byte = 0; byte < 16; ++byte) {
            const uint8_t v = kStsDrbgBprf[blk][byte];
            for (int b = 7; b >= 0; --b) {
                const float amp = ((v >> b) & 1) ? -1.f : 1.f;
                add_shaped_chip(y, n_out, off, amp, taps, n_taps);
                off += kStsSpreadingBprf;
            }
        }
    }
}

void add_sync_symbol(float* y,
                            size_t n_out,
                            size_t symbol_index,
                            int8_t polarity,
                            const int8_t* pc,
                            const float* taps,
                            size_t n_taps)
{
    if (polarity == 0)
        return;
    const size_t chip0 = symbol_index * openuwb::hrp::kHrpChipsPerSymbol;
    for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c) {
        if (pc[c] == 0)
            continue;
        add_shaped_chip(y, n_out, chip0 + c * openuwb::hrp::kHrpSpreadingFactor,
                        static_cast<float>(polarity * pc[c]), taps, n_taps);
    }
}

void bpm_add_pulses(float* y,
                           size_t n_out,
                           size_t chip0,
                           size_t nsym,
                           size_t cpb,
                           size_t cps,
                           const int8_t* spread,
                           const int8_t* g0,
                           const int8_t* g1,
                           const float* taps,
                           size_t n_taps)
{
    for (size_t s = 0; s < nsym; ++s) {
        const int8_t* sp = spread + s * cpb;
        const size_t hop = (sp[0] < 0) ? 1u : 0u;
        const size_t half = (g0[s] & 1) ? (cps / 2) : 0u;
        const size_t pos = chip0 + s * cps + half + hop * cpb;
        const float pol = (g1[s] & 1) ? -1.f : 1.f;
        for (size_t c = 0; c < cpb; ++c)
            add_shaped_chip(y, n_out, pos + c, pol * static_cast<float>(sp[c]),
                            taps, n_taps);
    }
}

bool add_pulse_event(PulseEvent* events,
                            size_t capacity,
                            size_t& count,
                            size_t sample_offset,
                            int sign)
{
    if (!events || count >= capacity || sample_offset > 0xffffffffu)
        return false;
    if (sign != 1 && sign != -1)
        return false;
    if (count && sample_offset <= events[count - 1].sample_offset)
        return false;
    events[count].sample_offset = static_cast<uint32_t>(sample_offset);
    events[count].sign = static_cast<int8_t>(sign);
    ++count;
    return true;
}

bool add_sync_symbol_events(PulseEvent* events,
                                   size_t capacity,
                                   size_t& count,
                                   size_t symbol_index,
                                   int8_t polarity,
                                   const int8_t* pc)
{
    if (polarity == 0)
        return true;
    const size_t chip0 = symbol_index * openuwb::hrp::kHrpChipsPerSymbol;
    for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c) {
        if (pc[c] == 0)
            continue;
        const size_t chip = chip0 + c * openuwb::hrp::kHrpSpreadingFactor;
        if (!add_pulse_event(events, capacity, count,
                             chip * openuwb::hrp::kHrpSamplesPerChip,
                             static_cast<int>(polarity) *
                                 static_cast<int>(pc[c])))
            return false;
    }
    return true;
}

bool add_sts_events(PulseEvent* events,
                           size_t capacity,
                           size_t& count,
                           size_t chip0)
{
    size_t off = chip0 + kStsGapChips;
    for (size_t blk = 0; blk < kStsDrbgBlocksBprf; ++blk) {
        for (size_t byte = 0; byte < 16; ++byte) {
            const uint8_t v = kStsDrbgBprf[blk][byte];
            for (int b = 7; b >= 0; --b) {
                const int sign = ((v >> b) & 1) ? -1 : 1;
                if (!add_pulse_event(events, capacity, count,
                                     off * openuwb::hrp::kHrpSamplesPerChip, sign))
                    return false;
                off += kStsSpreadingBprf;
            }
        }
    }
    return true;
}

bool bpm_add_pulse_events(PulseEvent* events,
                                 size_t capacity,
                                 size_t& count,
                                 size_t chip0,
                                 size_t nsym,
                                 size_t cpb,
                                 size_t cps,
                                 const int8_t* spread,
                                 const int8_t* g0,
                                 const int8_t* g1)
{
    for (size_t s = 0; s < nsym; ++s) {
        const int8_t* sp = spread + s * cpb;
        const size_t hop = (sp[0] < 0) ? 1u : 0u;
        const size_t half = (g0[s] & 1) ? (cps / 2) : 0u;
        const size_t pos = chip0 + s * cps + half + hop * cpb;
        const int pol = (g1[s] & 1) ? -1 : 1;
        for (size_t c = 0; c < cpb; ++c) {
            if (!add_pulse_event(events, capacity, count,
                                 (pos + c) * openuwb::hrp::kHrpSamplesPerChip,
                                 pol * static_cast<int>(sp[c])))
                return false;
        }
    }
    return true;
}

// Caller-guaranteed variant: the destination already has room for every
// PHR/payload event and all offsets are inside the packet, so the hot loop
// only performs linear stores (no per-pulse capacity/sign/monotonic checks).
void bpm_add_pulse_events_unchecked(PulseEvent* dst,
                                    size_t& idx,
                                    size_t chip0,
                                    size_t nsym,
                                    size_t cpb,
                                    size_t cps,
                                    const int8_t* spread,
                                    const int8_t* g0,
                                    const int8_t* g1)
{
    for (size_t s = 0; s < nsym; ++s) {
        const int8_t* sp = spread + s * cpb;
        const size_t hop = (sp[0] < 0) ? 1u : 0u;
        const size_t half = (g0[s] & 1) ? (cps / 2) : 0u;
        const size_t pos = chip0 + s * cps + half + hop * cpb;
        const int pol = (g1[s] & 1) ? -1 : 1;
        for (size_t c = 0; c < cpb; ++c) {
            dst[idx].sample_offset = static_cast<uint32_t>(
                (pos + c) * openuwb::hrp::kHrpSamplesPerChip);
            dst[idx].sign =
                static_cast<int8_t>(pol * static_cast<int>(sp[c]));
            ++idx;
        }
    }
}

float abs_peak(const float* y, size_t n)
{
    float peak = 0.f;
    size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        peak = std::max(peak, std::fabs(y[i]));
        peak = std::max(peak, std::fabs(y[i + 1]));
        peak = std::max(peak, std::fabs(y[i + 2]));
        peak = std::max(peak, std::fabs(y[i + 3]));
    }
    for (; i < n; ++i)
        peak = std::max(peak, std::fabs(y[i]));
    return peak;
}

bool prefix_key_matches(const PrefixCache& p,
                               const ModConfig& cfg,
                               size_t n_sfd,
                               uint64_t pulse_generation)
{
    if (p.pulse_generation != pulse_generation)
        return false;
    if (p.code_index != cfg.code_index ||
        p.sync_repetitions != cfg.sync_repetitions ||
        p.insert_sts != cfg.insert_sts || p.n_sfd != n_sfd)
        return false;
    if (p.pulse.shape != cfg.pulse.shape ||
        p.pulse.gaussian_sigma_ns != cfg.pulse.gaussian_sigma_ns ||
        p.pulse.blackman_bw_mhz != cfg.pulse.blackman_bw_mhz ||
        p.pulse.external_n_taps != cfg.pulse.external_n_taps)
        return false;
    const char* mode = cfg.sfd_mode ? cfg.sfd_mode : "";
    return std::strcmp(p.sfd_mode, mode) == 0;
}

void prefix_key_update(PrefixCache& p,
                              const ModConfig& cfg,
                              size_t n_sfd,
                              uint64_t pulse_generation)
{
    p.code_index = cfg.code_index;
    p.sync_repetitions = cfg.sync_repetitions;
    p.insert_sts = cfg.insert_sts;
    p.pulse = cfg.pulse;
    p.pulse_generation = pulse_generation;
    p.n_sfd = n_sfd;
    copy_sfd_key(p.sfd_mode, sizeof(p.sfd_mode), cfg.sfd_mode);
    p.valid = false;
    p.n_samples = 0;
    p.events_valid = false;
    p.event_count = 0;
}

bool ensure_prefix(const ModConfig& cfg,
                          const int8_t* sfd,
                          size_t n_sfd,
                          ModScratch& scratch,
                          const float* taps,
                          size_t n_taps)
{
    if (!prefix_key_matches(scratch.prefix, cfg, n_sfd,
                            scratch.pulse_generation))
        prefix_key_update(scratch.prefix, cfg, n_sfd,
                          scratch.pulse_generation);
    if (scratch.prefix.valid)
        return true;
    const int8_t* pc = openuwb::hrp::GetPreambleCode(cfg.code_index);
    const size_t sync_chips =
        cfg.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sfd_chips = n_sfd * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sts_chips = cfg.insert_sts ? kStsChipsBprf : 0;
    const size_t prefix_samples =
        (sync_chips + sfd_chips + sts_chips) * openuwb::hrp::kHrpSamplesPerChip;
    const size_t shaped = prefix_samples + n_taps;
    if (shaped == 0 || shaped > kMaxHrpTxSamples)
        return false;
    scratch.prefix.samples.resize(shaped);
    std::memset(scratch.prefix.samples.data(), 0, shaped * sizeof(float));
    float* y = scratch.prefix.samples.data();
    for (size_t r = 0; r < cfg.sync_repetitions; ++r)
        add_sync_symbol(y, shaped, r, 1, pc, taps, n_taps);
    for (size_t s = 0; s < n_sfd; ++s)
        add_sync_symbol(y, shaped, cfg.sync_repetitions + s, sfd[s], pc,
                        taps, n_taps);
    if (cfg.insert_sts)
        add_sts_pulses(y, shaped, sync_chips + sfd_chips, taps, n_taps);
    scratch.prefix.valid = true;
    scratch.prefix.n_samples = shaped;
    return true;
}

bool ensure_prefix_events(const ModConfig& cfg,
                                 const int8_t* sfd,
                                 size_t n_sfd,
                                 ModScratch& scratch)
{
    const uint64_t pulse_generation = scratch.pulse_generation;
    auto key_matches = [&](const PrefixCache& p) {
        return prefix_key_matches(p, cfg, n_sfd, pulse_generation);
    };
    auto cache_hit = [&](const PrefixCache& p) {
        return p.events_valid && key_matches(p);
    };

    // The active entry owns the working event buffer.  Callers that cleared
    // its capacity cannot be served from the LRU slots: keep the historical
    // fail-closed contract checked below.
    if (scratch.prefix.events.capacity() == 0)
        return false;

    if (cache_hit(scratch.prefix)) {
        scratch.prefix.last_used_seq = ++scratch.prefix_use_seq;
        return true;
    }

    const bool active_key_matches = key_matches(scratch.prefix);
    if (!active_key_matches) {
        // O(1) whole-entry swap: the previous active prefix moves into the
        // slot instead of being copied or regenerated.
        for (size_t i = 0; i < kPrefixCacheSlots; ++i) {
            PrefixCache& slot = scratch.prefix_slots[i];
            if (cache_hit(slot)) {
                std::swap(scratch.prefix, slot);
                scratch.prefix.last_used_seq = ++scratch.prefix_use_seq;
                return true;
            }
        }

        // Miss: reuse an empty slot if one exists, otherwise the least
        // recently used one.
        PrefixCache* victim = nullptr;
        for (size_t i = 0; i < kPrefixCacheSlots; ++i) {
            if (!scratch.prefix_slots[i].events_valid) {
                victim = &scratch.prefix_slots[i];
                break;
            }
        }
        if (!victim) {
            victim = &scratch.prefix_slots[0];
            for (size_t i = 1; i < kPrefixCacheSlots; ++i)
                if (scratch.prefix_slots[i].last_used_seq <
                    victim->last_used_seq)
                    victim = &scratch.prefix_slots[i];
        }
        // A never-used slot has no event storage.  Mirror the active buffer's
        // capacity before the O(1) swap so the working buffer never shrinks
        // (the historical capacity check below still governs the fit).
        const size_t want_cap = scratch.prefix.events.capacity();
        if (victim->events.capacity() < want_cap)
            victim->events.reserve(want_cap);
        std::swap(scratch.prefix, *victim);
        prefix_key_update(scratch.prefix, cfg, n_sfd, pulse_generation);
    }
    // Otherwise the key matches but only the event list is missing; regenerate
    // in place so the waveform cache (ensure_prefix) survives.

    const int8_t* pc = openuwb::hrp::GetPreambleCode(cfg.code_index);
    const size_t sync_chips =
        cfg.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sfd_chips = n_sfd * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t sts_chips = cfg.insert_sts ? kStsChipsBprf : 0;
    const size_t prefix_samples =
        (sync_chips + sfd_chips + sts_chips) * openuwb::hrp::kHrpSamplesPerChip;
    const size_t capacity = scratch.prefix.events.capacity();
    if (prefix_samples == 0 || capacity == 0 ||
        prefix_samples / openuwb::hrp::kHrpSamplesPerChip > capacity)
        return false;
    scratch.prefix.events.resize(prefix_samples /
                                 openuwb::hrp::kHrpSamplesPerChip);
    size_t count = 0;
    PulseEvent* const events = scratch.prefix.events.data();
    for (size_t r = 0; r < cfg.sync_repetitions; ++r)
        if (!add_sync_symbol_events(events, capacity, count, r, 1, pc))
            return false;
    for (size_t s = 0; s < n_sfd; ++s)
        if (!add_sync_symbol_events(events, capacity, count,
                                    cfg.sync_repetitions + s, sfd[s], pc))
            return false;
    if (cfg.insert_sts &&
        !add_sts_events(events, capacity, count, sync_chips + sfd_chips))
        return false;
    scratch.prefix.event_count = count;
    scratch.prefix.events_valid = true;
    scratch.prefix.events.resize(count);
    scratch.prefix.last_used_seq = ++scratch.prefix_use_seq;
    // Non-zero, process-monotonic token: every regenerated prefix gets a new
    // one, while a cache hit (above) returns the stable existing token.
    scratch.prefix.generation_token = ++scratch.prefix_generation_seq;
    return true;
}

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
