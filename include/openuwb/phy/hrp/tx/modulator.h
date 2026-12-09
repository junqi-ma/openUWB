/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * IEEE 802.15.4a HRP BPRF modulator (work grid 998.4 MS/s).
 *
 * Inverse of openuwb::hrp::rx for the frozen P1 profile: no STS, BPM-BPSK
 * 0.85 Mb/s PHR + 6.81 Mb/s payload.  MATLAB lrwpanWaveformGenerator is
 * the sample-level golden (testdata/realtime_demod_golden/window.cfile).
 *
 * Stage A (encode) turns a PSDU into sparse PulseEvents; Stage B (modulate)
 * expands them into a dense 998.4 MS/s CF32 waveform.  Both are pure
 * functions on an external ModScratch: reserve it once, never grow it on the
 * hot path.  Native-rate SC16 synthesis lives in waveform_synthesizer.h.
 *
 * Declaration-only header; the implementation bodies (the STS DRBG table,
 * the pulse-shaping lookup tables kStsDrbgBprf/kPulse48 and all modulator
 * code) live in lib/phy/hrp/tx/modulator.cc (openuwb_phy_hrp).
 */

#pragma once

#include <openuwb/phy/hrp/tx/pulse.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace hrp { namespace tx {

/// Stage A impulse contract.
///
/// Shaped accepts every valid pulse specification (Legacy / Gaussian /
/// Blackman / arbitrary External tap counts): this is the transmit path, and
/// the sparse synthesizer applies the shaping afterwards.
///
/// UnitImpulse keeps the External 2-tap identity contract used by SIC: the
/// event list is the raw +/-1 chip sequence and any real transmit shaping
/// belongs to the estimated CIR, not to remodulation.
enum class ImpulseMode : uint8_t {
    Shaped = 0,
    UnitImpulse = 1,
};

struct ModConfig {
    size_t code_index = 9;
    size_t sync_repetitions = 64;
    const char* sfd_mode = "ieee";
    bool insert_sts = false;
    float peak_amplitude = kDefaultPeakAmplitude;
    bool ranging = false;
    PulseSpec pulse;
    // Owned taps for PulseShape::External; must outlive modulation calls.
    std::vector<float> external_taps;
};

struct PrefixCache {
    bool valid = false;
    size_t code_index = 0;
    size_t sync_repetitions = 0;
    size_t n_sfd = 0;
    size_t n_samples = 0; // includes pulse tail into PHR
    bool insert_sts = false;
    PulseSpec pulse;
    uint64_t pulse_generation = 0;
    char sfd_mode[16] = {};
    std::vector<float> samples;
    // Sparse form of the same prefix.  It shares the key fields above; the
    // waveform and event caches are valid independently so a caller may use
    // either representation without forcing a regeneration of the other.
    std::vector<PulseEvent> events;
    size_t event_count = 0;
    bool events_valid = false;
    // LRU bookkeeping for the 8-slot prefix cache.  `generation_token` is a
    // process-wide-unique, monotonically increasing token handed to the
    // sparse synthesizer so it can identify a cached prefix without hashing
    // or re-scanning the event list.
    uint64_t last_used_seq = 0;
    uint64_t generation_token = 0;
};

// One PN spreading cache slot.  `spread` holds the full BPRF spreading
// sequence for `code_index` generated with `fill_bprf_spread`.
struct PnCacheEntry {
    std::vector<int8_t> spread;
    size_t code_index = 0;
    bool valid = false;
};

struct ModScratch {
    std::vector<int8_t> psdu_bits;
    std::vector<int8_t> rs_cw;
    std::vector<int8_t> conv_in;
    std::vector<int8_t> coded;
    std::vector<int8_t> phr19;
    // Active PN spreading sequence.  For codes 9..12 it is one of pn_slots,
    // kept here so existing `scratch.spread` consumers stay valid; the multi
    // slot cache below avoids regenerating the sequence on code changes.
    std::vector<int8_t> spread;
    size_t pn_code_index = 0;
    bool pn_valid = false;
    PnCacheEntry pn_slots[kPnCacheSlots];
    std::vector<int8_t> g0;
    std::vector<int8_t> g1;
    std::vector<float> iq_re;
    std::vector<float> iq_im; // zeros for VOLK interleave
    // Active prefix cache entry (also the working buffer).  prefix_slots is
    // the 8-entry LRU of immutable prefix snapshots; the active entry is
    // swapped with a slot on a hit, so a hit never copies the event list.
    PrefixCache prefix;
    PrefixCache prefix_slots[kPrefixCacheSlots];
    uint64_t prefix_use_seq = 0;        // monotonic LRU clock
    uint64_t prefix_generation_seq = 0; // monotonic generation token
    // Sparse output of encode_pulse_events().  Capacity is reserved once by
    // reserve(); the hot call only writes into the existing storage.
    std::vector<PulseEvent> pulse_events;
    size_t pulse_count = 0;
    size_t pulse_packet_samples = 0;
    // PHR + payload events of the split path.  Prefix events are referenced
    // directly from the prefix cache, so this buffer only ever holds the
    // per-frame dynamic tail.
    std::vector<PulseEvent> dynamic_events;
    size_t dynamic_count = 0;

    // Active pulse taps.  Empty for Legacy (uses the static kPulse48 table).
    std::vector<float> pulse_taps;
    PulseSpec pulse_spec;
    bool pulse_valid = false;
    uint64_t pulse_generation = 0;
    const float* external_src = nullptr;

    const float* pulse_data() const;
    size_t pulse_len() const;
    void invalidate_pn();
    void reserve(size_t max_psdu_bytes, size_t max_samples);
};

/// Validate the configured pulse and load its taps into the scratch.  Returns
/// false for an invalid specification or a missing External tap buffer.
bool ensure_pulse(const ModConfig& cfg, ModScratch& scratch);

namespace detail {

struct CodedGeometry {
    size_t n_base = 0;
    size_t n_out = 0;
    size_t nsym = 0;
    size_t n_enc_sym = 0;
    size_t sync_chips = 0;
    size_t sfd_chips = 0;
    size_t sts_chips = 0;
    size_t phr_chips = 0;
    size_t pay_chips = 0;
    size_t n_chips = 0;
    size_t phr_chip0 = 0;
};

using hrp::codec::fill_bprf_spread;

bool sfd_lookup(const char* mode, const int8_t*& data, size_t& n);
void encode_phr19(size_t psdu_bytes,
                  size_t sync_repetitions,
                  bool ranging,
                  std::vector<int8_t>& phr19);
void bytes_to_lsb_bits(const uint8_t* bytes,
                       size_t n,
                       std::vector<int8_t>& bits);
bool rs_encode_stream(const int8_t* data_bits,
                      size_t data_bits_n,
                      std::vector<int8_t>& coded);
bool encode_hrp_packet(const uint8_t* psdu,
                       size_t psdu_len,
                       const ModConfig& cfg,
                       ModScratch& scratch,
                       const int8_t* sfd,
                       size_t n_sfd,
                       CodedGeometry& g);

} // namespace detail

// ---------------------------------------------------------------------------
// Stage A: encode -> sparse impulse events.
// ---------------------------------------------------------------------------
//
// The returned view is owned by `scratch` and stays valid until the next
// modulation call on that scratch.
//
// Contract:
//   - out.events is strictly increasing in sample_offset and every sign is
//     +1 or -1;
//   - out.packet_samples == packet_samples_998p4(sync_repetitions, n_sfd,
//     psdu_len, insert_sts, &cfg.pulse), i.e. the full shaped packet length on
//     the 998.4 MS/s work grid;
//   - when prefix_event_count_out is non-null it receives the number of
//     leading events belonging to SYNC + SFD + STS, strictly before phr_chip0
//     (0 when the pulse list is empty or the prefix cache is unavailable).
bool encode_pulse_events(const uint8_t* psdu,
                         size_t psdu_len,
                         const ModConfig& cfg,
                         ModScratch& scratch,
                         size_t sample_cap,
                         PulseEventList& out,
                         ImpulseMode mode = ImpulseMode::Shaped,
                         size_t* prefix_event_count_out = nullptr);

/// Unified split event generator.  prefix_events + dynamic_events are strictly
/// increasing as a whole, every sign is +1/-1, and packet_samples is the full
/// shaped length on the 998.4 MS/s work grid.  The prefix view is owned by the
/// prefix cache and the dynamic view by `scratch`; both stay valid until the
/// next modulation call.
bool encode_split_pulse_events(const uint8_t* psdu,
                               size_t psdu_len,
                               const ModConfig& cfg,
                               ModScratch& scratch,
                               size_t sample_cap,
                               SplitPulseEvents& out,
                               ImpulseMode mode = ImpulseMode::Shaped);

/// SYNC + SFD + STS sparse events only (no PHR/payload).
bool encode_prefix_events(const ModConfig& cfg,
                          ModScratch& scratch,
                          size_t sample_cap,
                          PulseEventList& out,
                          ImpulseMode mode = ImpulseMode::UnitImpulse);

// ---------------------------------------------------------------------------
// Stage B: dense 998.4 MS/s work-grid expansion.
// ---------------------------------------------------------------------------

/// Expand a full packet into a dense CF32 waveform.  In UnitImpulse mode the
/// waveform is written as real +/-1 impulses into scratch.iq_re and `out` is
/// ignored (out may be null); out_n receives the sample count either way.
bool modulate_waveform(const uint8_t* psdu,
                       size_t psdu_len,
                       const ModConfig& cfg,
                       ModScratch& scratch,
                       std::complex<float>* out,
                       size_t out_cap,
                       size_t& out_n,
                       ImpulseMode mode = ImpulseMode::Shaped);

/// Expand the SYNC + SFD + STS prefix into a dense CF32 waveform.
bool modulate_prefix_waveform(const ModConfig& cfg,
                              ModScratch& scratch,
                              std::complex<float>* out,
                              size_t out_cap,
                              size_t& out_n);

} } // namespace hrp::tx
} // namespace openuwb
