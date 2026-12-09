/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Sparse TX waveform synthesizer (internal to phy/hrp/tx).
 *
 * Turns the unit-impulse event list produced by
 * openuwb::hrp::tx::encode_pulse_events() into native-rate complex<int16_t>
 * samples without ever materialising the complex baseband waveform or the
 * per-frame full-rate float buffer.
 *
 * Math: for a shaping kernel p[j] (0 <= j < P), a resampler kernel h[t]
 * (0 <= t < T) and interpolation L / decimation M, one impulse at work-grid
 * sample n with sign s contributes
 *
 *     y[m] = s * sum_j p[j] * h(m*M - (n+j)*L)
 *
 * Writing n*L = q*M + r (0 <= r < M) turns this into one of M real
 * composite kernels g_r[dm] = sum_j p[j] * h(dm*M - r - j*L).  The kernel is
 * real, so the accumulated tile is a real buffer and the complex SC16 output
 * is produced only at quantization time (I = sample, Q = 0), or by the
 * optional digital NCO.
 *
 * The class owns every buffer.  prepare() is the only allocating call on the
 * configuration path; synthesize_sc16() never allocates once the caller has
 * reserved out_sc16.
 *
 * This is a private implementation header: only phy/hrp/tx internals and
 * dedicated single-module QA may include it.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

struct SparseSynthConfig {
    uint32_t interp = 48;   // 48 (737.28 MS/s) or 32 (491.52 MS/s)
    uint32_t decim = 65;
    double native_rate_hz = 737280000.0;
    std::vector<float> resampler_taps; // T taps (2707 for the shipped profiles)
    size_t max_pulse_taps = 512;       // P > this falls back to the legacy path
    /// Opt-in per-stage profiling.  The baseband layer performs no
    /// environment access; the caller (runtime TX engine) sets it explicitly.
    bool enable_stage_profile = false;
};

/// Output of the split (zero-copy prefix) synthesis path.  `prefix_ref` is
/// either a cache hit or the freshly built snapshot; `tail_sc16` points at
/// the caller-owned dynamic tail buffer covering [prefix_samples, N).
struct SparseSynthSplitOutput {
    std::shared_ptr<const PrefixSnapshot> prefix_ref;
    std::vector<std::complex<int16_t>>* tail_sc16 = nullptr;
    size_t total_native_samples = 0;
    size_t prefix_samples = 0;
};

struct SparseSynthFrameParams {
    const float* pulse_taps = nullptr; // P taps on the 998.4 MS/s work grid
    size_t pulse_len = 0;

    /// Legacy-compatible packet normalisation target (ModConfig value).
    float peak_amplitude = 0.8f;
    /// Extra per-frame digital gain, applied on top of the gain mode.
    float amplitude_scale = 1.0f;
    /// ExplicitScale only; <= 0 is rejected for that mode.
    float sc16_scale = 0.0f;
    /// FixedNominal reference raw peak.  <= 0 means "measure the first frame
    /// and freeze that value" for this synth instance.
    float nominal_peak = 0.0f;

    GainMode gain_mode = GainMode::AutoPeak;

    /// Optional zero-latency digital frequency offset.  When non-zero the real
    /// tile is rotated into a complex tile before quantization instead of
    /// being emitted as (I, 0).
    double digital_cfo_hz = 0.0;

    /// Number of leading events belonging to SYNC+SFD+STS, strictly before
    /// phr_chip0.  Zero disables the native prefix snapshot.
    size_t prefix_event_count = 0;
    bool enable_prefix_snapshot = true;
    /// Caller-provided invalidation token for the prefix snapshot (e.g. a
    /// hash of code/sync/sfd/sts/pulse).  Zero falls back to comparing the
    /// prefix events themselves.
    uint64_t prefix_generation = 0;

    /// Trust the caller's event list.  External/QA callers leave this false
    /// so the full monotonicity and bounds validation still runs; the
    /// openuwb::hrp::tx::WaveformSynthesizer sets it for events it just
    /// generated itself, which skips the repeated prefix scan.
    bool events_trusted = false;
};

class UWB_API SparseSynth {
public:
    SparseSynth();
    ~SparseSynth();

    SparseSynth(SparseSynth&&) noexcept;
    SparseSynth& operator=(SparseSynth&&) noexcept;

    SparseSynth(const SparseSynth&) = delete;
    SparseSynth& operator=(const SparseSynth&) = delete;

    /// Allocate all tables and buffers for a frame of at most
    /// max_native_samples SC16 samples.
    bool prepare(const SparseSynthConfig& cfg,
                 size_t max_native_samples,
                 std::string& error);

    /// Sparse kernels cover P <= max_pulse_taps.  Longer External pulses
    /// must fall back to openuwb::hrp::tx::modulate_waveform + RationalResampler.
    bool supports_pulse(size_t pulse_len) const;

    /// Synthesize one frame.  out_sc16 is resized to the exact native
    /// length; reserve(max_native_samples()) before the hot path to avoid
    /// reallocation.  `events` is the strictly increasing pulse list returned
    /// by openuwb::hrp::tx::encode_pulse_events(); `packet_samples` is the
    /// work-grid packet length from the same PulseEventList.
    bool synthesize_sc16(const PulseEvent* events,
                         size_t event_count,
                         size_t packet_samples,
                         const SparseSynthFrameParams& params,
                         std::vector<std::complex<int16_t>>& out_sc16,
                         SparseSynthStats* stats = nullptr,
                         std::string* error = nullptr);

    /// Split synthesis: the prefix events are cached as an immutable SC16
    /// snapshot (zero-copy on a hit) and only the PHR+payload dynamic tail is
    /// written into `*out.tail_sc16`.  The concatenation
    /// `out.prefix_ref->sc16[0 .. prefix_samples)` ++
    /// `out.tail_sc16[0 .. total_native_samples - prefix_samples)`
    /// is bit-identical to synthesize_sc16() over the full event list.
    bool synthesize_split_sc16(const PulseEvent* prefix_events,
                               size_t prefix_count,
                               const PulseEvent* dynamic_events,
                               size_t dynamic_count,
                               size_t packet_samples,
                               const SparseSynthFrameParams& params,
                               SparseSynthSplitOutput& out,
                               SparseSynthStats* stats = nullptr,
                               std::string* error = nullptr);

    void invalidate_prefix_snapshot();
    void set_nominal_peak(float peak);

    bool prepared() const;
    size_t max_native_samples() const;
    size_t kernel_length() const;
    uint32_t interp() const;
    uint32_t decim() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// Global QA switch: force the scalar reference implementation.  Both the
/// AVX2 and AVX-512 paths must be bit-identical to it.
UWB_API void set_sparse_simd_disabled(int disabled);
UWB_API bool is_sparse_simd_disabled();

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
