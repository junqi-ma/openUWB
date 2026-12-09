/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Multi-TX (dual-channel jammer) contract for the UWB EchoTimer
 * (X410 C++ dual-TX high-performance Radar CIR).
 *
 * Header-only, UHD-free.  Implements planning §5.1–§5.4 shared by the
 * EchoTimer worker, the Fake backend (QA) and the real UHD backend:
 *
 *   - kEchoMaxTxChannels = 4 fixed upper bound;
 *   - TxBurstFragment: one fragment carrying N equal-length buffer
 *     pointers (one per TX channel);
 *   - deterministic PCG/xorshift PRNG for per-pulse jammer delay
 *     (no std::uniform_int_distribution — cross-STL consistency is not
 *     guaranteed);
 *   - zero-copy multi-channel layout planner: sense is parked at D,
 *     jammer at D + delay, L = max(D+sense_len, 2D+jam_len) fixed at arm
 *     time; each burst only recomputes integer boundaries and pointers
 *     into per-channel waveforms or a preallocated zero scratch —
 *     never a (2, L) fill+copy.
 */

#pragma once
#include <openuwb/support/api.h>
#include <openuwb/support/burst_schedule_grid.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

// Fixed upper bound on TX channels (§5.1).  All hot-path arrays are
// sized by this constant; configured counts are 1..kEchoMaxTxChannels.
inline constexpr size_t kEchoMaxTxChannels = 4;

// One multi-channel TX fragment.  All configured channels carry the
// SAME count for the SAME offset: every UHD send uses
// buffers.size() == tx_channel_count with identical nsamps.
struct TxBurstFragment {
    const int16_t* tx_data[kEchoMaxTxChannels] = {};
    uint64_t offset = 0; // element offset inside the physical burst [0, L)
    uint64_t count = 0;  // elements in this fragment (per channel)
    unsigned flags = 0;  // kFlag* bits (same contract as BurstFragment)
    int64_t device_ticks = 0; // command time when kFlagTimeSpec
};

// Jammer delay mode (schedule PDU "jam_delay_mode": 0 = fixed, 1 = uniform,
// 2 = preamble_overlap / real packet collision).
enum class JamDelayMode : uint8_t {
    Fixed = 0,
    Uniform = 1,
    PreambleOverlap = 2,
};

// ---------------------------------------------------------------------------
// Deterministic PRNG (§5.4): PCG-XSH-RR 32-bit output, 64-bit LCG state.
// Fixed algorithm, reproducible across STL implementations, no allocation.
// ---------------------------------------------------------------------------
class JamDelayRng
{
public:
    JamDelayRng() = default;
    UWB_API explicit JamDelayRng(uint64_t seed);

    UWB_API void seed_rng(uint64_t seed);

    UWB_API uint32_t next_u32();

    // Unbiased integer in [lo, hi] inclusive (Lemire multiply-high with
    // rejection; deterministic for a given stream).  lo may be negative.
    UWB_API int64_t next_range_inclusive(int64_t lo, int64_t hi);

    // Same mapping, but ALWAYS consumes at least one 32-bit draw — even for
    // a degenerate [lo, hi] span.  The preamble-overlap contract fixes the
    // per-burst draw count so a single-value L (or fixed side) can never
    // shift the sequence of later pulses.
    UWB_API int64_t next_range_consume(int64_t lo, int64_t hi);

private:
    uint64_t d_state = 0;
    uint64_t d_inc = 1442695040888963407ULL;
};

// Preamble-overlap per-burst draw (planning §4).  Exactly two sampler
// invocations per attempted burst: the first selects the overlap
// repetition count L in [lo, hi]; the second selects the side, consumed
// even when the side mode is fixed (or L is degenerate) so configuration
// branches and special values never shift later pulses' sequence.
// `side_out`: 0 = lead, 1 = lag.
UWB_API void
draw_overlap_reps(JamDelayRng& rng, int64_t lo, int64_t hi,
                  bool random_side, int64_t& reps_out, int& side_out);

// ---------------------------------------------------------------------------
// Zero-copy layout planner (§5.4).
//
// Arm-time geometry (fixed for the whole grid):
//   sense_begin = D, sense_end = D + sense_len
//   L = max(D + sense_len, 2D + jam_len)
// Per-pulse jammer placement:
//   jam_begin = D + delay, jam_end = jam_begin + jam_len, delay in [-D, +D]
// Per burst the planner emits the sorted unique boundary set
// {0, sense_begin, sense_end, jam_begin, jam_end, L} (2..5 entries) and
// the caller resolves each fragment's per-channel pointer to either the
// channel waveform slice or the shared zero scratch.
// ---------------------------------------------------------------------------
struct MultiTxGeometry {
    uint64_t sense_len = 0;
    uint64_t jam_len = 0;   // 0 = jammer silent (row all zero)
    uint64_t half_span_D = 0; // D >= 0 (0 = fixed-delay legacy placement)
    uint64_t phys_len_L = 0;  // arm-time fixed L
    uint64_t sense_begin = 0; // == D
};

UWB_API bool
prepare_multitx_geometry(uint64_t sense_len,
                         uint64_t jam_len,
                         uint64_t half_span_D,
                         MultiTxGeometry& out,
                         std::string* error = nullptr);

// ---------------------------------------------------------------------------
// Asymmetric contiguous-window geometry (planning §5.2, preamble overlap).
//
// A real packet-collision delay table spans dmin <= dmax (lead gives
// negative delays, lag positive; a single-direction table may lie wholly
// on one side).  Instead of a symmetric pad D = max(abs(delay)):
//   P = max(0, -dmin)         sense parked offset
//   R = dmax - dmin           jammer pointer slide
//   L = max(P + sense_len, P + dmax + jam_len)
//   jam backing = L + R, jam wave at P + dmax
//   jam window begin(delay) = dmax - delay in [0, R]
// This strictly degenerates to the uniform geometry for dmin=-D, dmax=+D.
// ---------------------------------------------------------------------------
struct MultiTxSpanGeometry {
    uint64_t sense_len = 0;
    uint64_t jam_len = 0;
    int64_t dmin = 0;
    int64_t dmax = 0;
    uint64_t P = 0;            // max(0, -dmin): sense parked offset
    uint64_t R = 0;            // dmax - dmin (jammer slide)
    uint64_t phys_len_L = 0;
    uint64_t sense_begin = 0;       // == P
    uint64_t jam_wave_begin = 0;    // == P + dmax
    uint64_t backing_len = 0;       // == L + R
};

UWB_API bool
prepare_overlap_geometry(uint64_t sense_len, uint64_t jam_len,
                         int64_t dmin, int64_t dmax,
                         MultiTxSpanGeometry& out,
                         std::string* error = nullptr);

// Per-burst boundary set.  Returns the sorted unique boundaries in
// `bounds[0..*count)` with bounds[0] == 0 and bounds[count-1] == L.
// Count is 2..5.  delay_native is in [-D, +D] (0 when D == 0).
UWB_API size_t
multitx_burst_bounds(const MultiTxGeometry& g,
                     int64_t delay_native,
                     uint64_t* bounds,
                     size_t cap);

// Resolve one channel's pointer for fragment [off, off+count):
// pointer into `wave` when the fragment overlaps [begin, begin+len),
// else the shared zero scratch at the same offset.  `wave` is the
// channel's effective waveform base; `zero` is the preallocated all-zero
// scratch (capacity >= L).  Returns nullptr only when count == 0.
UWB_API const int16_t*
multitx_channel_ptr(const int16_t* wave,
                    uint64_t wave_begin,
                    uint64_t wave_len,
                    const int16_t* zero,
                    uint64_t off,
                    uint64_t count);

// ---------------------------------------------------------------------------
// Contiguous multi-TX window bank (2026-09-20 remediation).
//
// Production send path no longer splits at sensing/jammer begin/end.
// Arm-time materialization builds one dense row per non-jam channel of
// length L, plus a jammer backing of length L+2D (uniform) so a per-pulse
// delay only slides the jammer read pointer.  Hot path: one fragment of
// count L; TX0 pointer/length/sample positions are identical every burst.
//
//   jam_backing_length(L, D) = L + 2D
//   jam_wave_begin(D)        = 2D
//   jam_window_begin(D, d)   = D - delta,  delta in [-D, +D]
// ---------------------------------------------------------------------------
struct MultiTxWindowBank {
    uint64_t tx_len = 0;                 // L, samples/channel
    uint64_t sense_offset = 0;           // D (uniform) / P (overlap)
    uint64_t jam_backing_wave_begin = 0; // 2D (uniform) / R (overlap)
    int64_t jam_dmin = 0;                // delay span lower bound
    int64_t jam_dmax = 0;                // delay span upper bound
    size_t channel_count = 0;
    size_t jam_channel = 1;
    JamDelayMode delay_mode = JamDelayMode::Fixed;

    std::array<std::vector<int16_t>, kEchoMaxTxChannels> dense_rows;
    std::vector<int16_t> jam_backing; // empty in fixed mode
};

UWB_API bool
jam_backing_length(uint64_t L, uint64_t D, uint64_t& out,
                   std::string* error = nullptr);

UWB_API bool
jam_wave_begin(uint64_t D, uint64_t& out, std::string* error = nullptr);

UWB_API bool
jam_window_begin(uint64_t D, int64_t delta, uint64_t& out,
                 std::string* error = nullptr);

// Bytes occupied by dense rows + jam backing (diagnostics / memory report).
UWB_API uint64_t
multitx_window_bank_bytes(const MultiTxWindowBank& bank);

// Logical L-sample jammer window for delay `delta` (zeros + jam at D+delta).
// `out` must hold L SC16 pairs (2L int16).  Returns false on overflow.
UWB_API bool
compose_jam_window(const int16_t* jam,
                   uint64_t jam_len,
                   uint64_t L,
                   uint64_t D,
                   int64_t delta,
                   int16_t* out,
                   std::string* error = nullptr);

// Materialize dense rows / jam backing.  Control path only (schedule
// handler); never called from the per-burst hot path.
//
// waves[c] / wave_lens[c] are the effective SC16 waveforms (pairs).
// bases[c] is the frozen base offset inside L (sense D = bases[0]).
UWB_API bool
materialize_multitx_window_bank(const int16_t* const waves[],
                                const uint64_t* wave_lens,
                                const uint64_t* bases,
                                size_t nch,
                                size_t jam_ch,
                                uint64_t L,
                                JamDelayMode mode,
                                uint64_t max_tx_samples,
                                MultiTxWindowBank& out,
                                std::string* error = nullptr);

// Materialize dense rows + jammer backing for an explicit asymmetric span
// geometry (preamble overlap).  Control path only.  The sense channel is
// parked at geom.P; the jammer channel's dense row stays zeros and the
// waveform lives once in jam_backing at geom.jam_wave_begin.
UWB_API bool
materialize_multitx_span_bank(const int16_t* const waves[],
                              const uint64_t* wave_lens,
                              const uint64_t* bases,
                              size_t nch,
                              size_t jam_ch,
                              const MultiTxSpanGeometry& geom,
                              uint64_t max_tx_samples,
                              MultiTxWindowBank& out,
                              std::string* error = nullptr);

// Per-burst jammer pointer: uniform/overlap slide the backing window;
// fixed returns the already-placed dense row.  Never allocates.
UWB_API const int16_t*
multitx_jam_ptr(const MultiTxWindowBank& bank, int64_t delta,
                std::string* error = nullptr);

} // namespace radio
} // namespace openuwb

