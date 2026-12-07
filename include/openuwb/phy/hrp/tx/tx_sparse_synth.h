/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Sparse TX waveform synthesizer (openuwb_dsp).
 *
 * Turns the unit-impulse pulse list produced by
 * openuwb::hrp::tx::generate_pulse_events() into native-rate complex<int16_t> samples
 * without ever materialising the complex baseband waveform or the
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
 * optional digital NCO in Phase 3.
 *
 * The class owns every buffer.  prepare() is the only allocating call on the
 * configuration path; synthesize_sc16() never allocates once the caller has
 * reserved out_sc16.
 *
 * This header must stay free of openuwb/phy headers: the dependency chain is
 * support -> dsp -> phy_hrp.  Only the pulse taps and their length are
 * needed here, so the PHY PulseSpec type is deliberately not part of this
 * contract.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/tx/tx_pulse_event.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace hrp { namespace tx {

enum class TxGainMode : uint8_t {
    /// Scan the current frame's real peak and scale to
    /// 32767 * 0.99 / peak (legacy per-frame full-scale behaviour).
    AutoPeak = 0,
    /// Freeze a nominal reference peak (measured once when nominal_peak <= 0)
    /// and scale every frame with the same gain.  Keeps transmit power
    /// constant across changing code/sync/length frames.
    FixedNominal = 1,
    /// Use the caller-provided sc16_scale * amplitude_scale verbatim.
    ExplicitScale = 2,
};

struct TxSparseSynthConfig {
    uint32_t interp = 48;   // 48 (737.28 MS/s) or 32 (491.52 MS/s)
    uint32_t decim = 65;
    double native_rate_hz = 737280000.0;
    std::vector<float> resampler_taps; // T taps (2707 for the shipped profiles)
    size_t max_pulse_taps = 512;       // P > this falls back to the legacy path
    /// Opt-in per-stage profiling.  Replaces the historical
    /// UWB_TX_SPARSE_PROFILE environment probe: the baseband layer performs no
    /// environment access, the caller (runtime TX engine) sets it explicitly.
    bool enable_stage_profile = false;
};

/// Opt-in per-stage timing breakdown.  Enable with the environment variable
/// UWB_TX_SPARSE_PROFILE=1 (read once in prepare()); when disabled every field
/// stays zero and the hot path is unchanged.  All values are microseconds.
struct TxSparseSynthProfile {
    double setup_us = 0.0;          // validation, length math, out resize
    double kernel_us = 0.0;         // composite kernel rebuild (0 on cache hit)
    double accumulate_us = 0.0;     // sparse accumulation + tile clear
    double quantize_us = 0.0;       // NCO rotation + SC16 quantization
    double scan_peak_us = 0.0;      // AutoPeak / nominal peak scan
    double prefix_copy_us = 0.0;    // cached prefix SC16 memcpy
    double prefix_refresh_us = 0.0; // snapshot save + overlap recompute
    double event_gen_us = 0.0;      // filled in by openuwb::hrp::tx::WaveformSynthesizer
};

struct TxSparseSynthStats {
    size_t events = 0;
    size_t native_samples = 0;
    size_t prefix_samples = 0;
    size_t saturated = 0;
    float peak_abs = 0.0f;
    float scale_used = 0.0f;
    bool prefix_hit = false;
    bool non_finite = false;
    double synth_us = 0.0;
    bool profiled = false;
    TxSparseSynthProfile profile;
};

/// Immutable cached SYNC+SFD+STS native SC16 waveform.  Handed to the burst
/// sender through a shared_ptr, so an LRU eviction on the worker can never
/// invalidate a prefix that is still in flight.
struct UWB_API TxPrefixSnapshot {
    std::vector<std::complex<int16_t>> sc16;
    size_t prefix_samples = 0;
    size_t saturated = 0;
    float peak_abs = 0.0f;
    bool non_finite = false;
    uint64_t key_hash = 0;
};

/// Output of the split (zero-copy prefix) synthesis path.  `prefix_ref` is
/// either a cache hit or the freshly built snapshot; `tail_sc16` points at
/// the caller-owned dynamic tail buffer covering [prefix_samples, N).
struct TxSparseSynthSplitOutput {
    std::shared_ptr<const TxPrefixSnapshot> prefix_ref;
    std::vector<std::complex<int16_t>>* tail_sc16 = nullptr;
    size_t total_native_samples = 0;
    size_t prefix_samples = 0;
};

struct TxSparseSynthFrameParams {
    const float* pulse_taps = nullptr; // P taps on the 998.4 MS/s work grid
    size_t pulse_len = 0;

    /// Legacy-compatible packet normalisation target (HrpModConfig value).
    float peak_amplitude = 0.8f;
    /// Extra per-frame digital gain, applied on top of the gain mode.
    float amplitude_scale = 1.0f;
    /// ExplicitScale only; <= 0 is rejected for that mode.
    float sc16_scale = 0.0f;
    /// FixedNominal reference raw peak.  <= 0 means "measure the first frame
    /// and freeze that value" for this synth instance.
    float nominal_peak = 0.0f;

    TxGainMode gain_mode = TxGainMode::AutoPeak;

    /// Optional zero-latency digital frequency offset (Phase 3).  When
    /// non-zero the real tile is rotated into a complex tile before
    /// quantization instead of being emitted as (I, 0).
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
    /// openuwb::hrp::tx::WaveformSynthesizer sets it for events it just generated itself, which
    /// skips the repeated prefix scan.
    bool events_trusted = false;
};

class UWB_API TxSparseSynth {
public:
    TxSparseSynth();
    ~TxSparseSynth();

    TxSparseSynth(TxSparseSynth&&) noexcept;
    TxSparseSynth& operator=(TxSparseSynth&&) noexcept;

    TxSparseSynth(const TxSparseSynth&) = delete;
    TxSparseSynth& operator=(const TxSparseSynth&) = delete;

    /// Allocate all tables and buffers for a frame of at most
    /// max_native_samples SC16 samples.
    bool prepare(const TxSparseSynthConfig& cfg,
                 size_t max_native_samples,
                 std::string& error);

    /// Sparse kernels cover P <= max_pulse_taps.  Longer External pulses
    /// must fall back to openuwb::hrp::tx::modulate_one + RationalResampler.
    bool supports_pulse(size_t pulse_len) const;

    /// Synthesize one frame.  out_sc16 is resized to the exact native
    /// length; reserve(max_native_samples()) before the hot path to avoid
    /// reallocation.  `events` is the strictly increasing pulse list returned
    /// by openuwb::hrp::tx::generate_pulse_events(); `packet_samples` is the work-grid
    /// packet length from the same PulseList.
    bool synthesize_sc16(const TxPulseEvent* events,
                         size_t event_count,
                         size_t packet_samples,
                         const TxSparseSynthFrameParams& params,
                         std::vector<std::complex<int16_t>>& out_sc16,
                         TxSparseSynthStats* stats = nullptr,
                         std::string* error = nullptr);

    /// Split synthesis: the prefix events are cached as an immutable SC16
    /// snapshot (zero-copy on a hit) and only the PHR+payload dynamic tail is
    /// written into `*out.tail_sc16`.  The concatenation
    /// `out.prefix_ref->sc16[0 .. prefix_samples)` ++
    /// `out.tail_sc16[0 .. total_native_samples - prefix_samples)`
    /// is bit-identical to synthesize_sc16() over the full event list.
    bool synthesize_split_sc16(const TxPulseEvent* prefix_events,
                               size_t prefix_count,
                               const TxPulseEvent* dynamic_events,
                               size_t dynamic_count,
                               size_t packet_samples,
                               const TxSparseSynthFrameParams& params,
                               TxSparseSynthSplitOutput& out,
                               TxSparseSynthStats* stats = nullptr,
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
UWB_API void set_tx_sparse_simd_disabled(int disabled);
UWB_API bool is_tx_sparse_simd_disabled();

} } // namespace hrp::tx
} // namespace openuwb
