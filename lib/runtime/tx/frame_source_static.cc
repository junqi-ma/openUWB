/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX frame sources: pull-model frame descriptors for the real-time TX
 * pipeline.  See include/openuwb/runtime/tx/tx_frame_source.h for the frozen
 * contract.
 *
 * Implementation notes
 * --------------------
 *   - Every source reserves/reuses the caller's openuwb::runtime::tx::TxFrameScheduleSpec::synth.psdu storage.
 *     After the first next_frame() the steady-state path only resizes within
 *     the already reserved capacity.
 *   - File / stdin / UDP / queue input is sliced into fixed-size frames.
 *     A partial frame at EOF is emitted once (padded or short); a temporary
 *     underrun follows the configured TxUnderrunPolicy.
 *   - ScheduleFrameSource keeps all const char* SFD spellings in an owning
 *     pool so the pointer copied into ModConfig stays valid across calls.
 *   - JSONL is parsed with a tiny self-contained scanner (no third-party
 *     dependency).  Files/sockets/JSON are explicitly on the slow path and
 *     may allocate.
 */

#include <openuwb/runtime/tx/tx_frame_source.h>

#include <openuwb/radio/uhd_config.h>

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "frame_source_internal.h"

namespace openuwb {
namespace runtime { namespace tx {

namespace detail {

bool is_blank(const std::string& s)
{
    for (char c : s) {
        if (!std::isspace(static_cast<unsigned char>(c)))
            return false;
    }
    return true;
}

void write_le16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

void write_le32(uint8_t* p, uint32_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

/// Known SFD spellings point at string literals so their lifetime is
/// process-wide.  Unknown spellings are returned untouched (the caller owns
/// them); ScheduleFrameSource additionally interns its JSONL vocabulary.
const char* canonical_sfd(const char* sfd)
{
    static const char* const kKnown[] = {
        "ieee", "decawave", "4z1", "4z2", "4z3", "4z4"
    };
    if (!sfd)
        return sfd;
    for (const char* k : kKnown) {
        if (std::strcmp(sfd, k) == 0)
            return k;
    }
    return sfd;
}

/// Copy an ModConfig without the vector reallocation that a plain
/// assignment would perform once out.synth.mod_cfg already has capacity.
void copy_mod_cfg(openuwb::hrp::tx::ModConfig& dst, const openuwb::hrp::tx::ModConfig& src)
{
    dst.code_index = src.code_index;
    dst.sync_repetitions = src.sync_repetitions;
    dst.sfd_mode = canonical_sfd(src.sfd_mode);
    dst.insert_sts = src.insert_sts;
    dst.peak_amplitude = src.peak_amplitude;
    dst.ranging = src.ranging;
    dst.pulse = src.pulse;
    if (dst.external_taps.size() != src.external_taps.size())
        dst.external_taps.resize(src.external_taps.size());
    if (!src.external_taps.empty()) {
        std::copy(src.external_taps.begin(), src.external_taps.end(),
                  dst.external_taps.begin());
    }
}

void assign_psdu(std::vector<uint8_t>& dst, const uint8_t* src, size_t n)
{
    if (n == 0) {
        dst.clear();
        return;
    }
    if (dst.capacity() < n)
        dst.reserve(n);
    dst.assign(src, src + n);
}

/// Deterministic filler for psdu_bytes_seq / JSONL psdu_bytes growth:
/// byte i (index within the PSDU) is i & 0xff, so the result is reproducible
/// and independent of the previous frame's contents.
void resize_psdu_deterministic(std::vector<uint8_t>& v, size_t n)
{
    const size_t old = v.size();
    if (v.capacity() < n)
        v.reserve(n);
    v.resize(n);
    for (size_t i = old; i < n; ++i)
        v[i] = static_cast<uint8_t>(i & 0xffu);
}

bool valid_pulse_spec(const openuwb::hrp::tx::PulseSpec& pulse)
{
    switch (pulse.shape) {
    case openuwb::hrp::tx::PulseShape::Gaussian:
        return std::isfinite(pulse.gaussian_sigma_ns) &&
               pulse.gaussian_sigma_ns > 0.0f;
    case openuwb::hrp::tx::PulseShape::Blackman:
        return std::isfinite(pulse.blackman_bw_mhz) &&
               pulse.blackman_bw_mhz > 0.0f &&
               pulse.blackman_bw_mhz < 499.2f;
    case openuwb::hrp::tx::PulseShape::External:
        return pulse.external_n_taps >= 2 &&
               pulse.external_n_taps <= openuwb::hrp::tx::kMaxExternalPulseTaps;
    default:
        return true;
    }
}

bool validate_mod_cfg(const openuwb::hrp::tx::ModConfig& cfg, std::string& error)
{
    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!openuwb::hrp::tx::detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0) {
        error = "invalid SFD mode";
        return false;
    }
    if (cfg.sync_repetitions > kMaxSyncRepetitions) {
        error = "sync_repetitions exceeds 2048";
        return false;
    }
    if (!valid_pulse_spec(cfg.pulse)) {
        error = "invalid pulse specification";
        return false;
    }
    if (cfg.pulse.shape == openuwb::hrp::tx::PulseShape::External &&
        cfg.external_taps.size() != cfg.pulse.external_n_taps) {
        error = "external pulse tap count does not match external_n_taps";
        return false;
    }
    return true;
}

bool validate_psdu_size(size_t n, bool /*append_fcs*/, std::string& error)
{
    if (n > kMaxPsduBytes) {
        error = "PSDU length exceeds 125 bytes";
        return false;
    }
    return true;
}

bool validate_sync_value(size_t sync, std::string& error)
{
    if (sync == 0 || sync > kMaxSyncRepetitions) {
        error = "sync must be in 1..2048";
        return false;
    }
    return true;
}

size_t stream_payload_capacity(const StreamFrameSourceConfig& cfg)
{
    return cfg.stream_header ? cfg.psdu_bytes - kStreamHeaderBytes
                             : cfg.psdu_bytes;
}

bool validate_stream_cfg(const StreamFrameSourceConfig& cfg,
                         std::string& error)
{
    if (cfg.psdu_bytes < 1 || cfg.psdu_bytes > kMaxPsduBytes) {
        error = "psdu_bytes must be in 1..125";
        return false;
    }
    if (cfg.stream_header && cfg.psdu_bytes < kStreamHeaderBytes + 1) {
        error = "stream_header requires psdu_bytes >= 7";
        return false;
    }
    if (!validate_psdu_size(cfg.psdu_bytes, true, error))
        return false;
    if (!validate_mod_cfg(cfg.mod_cfg, error))
        return false;
    return true;
}

/// Shared by StreamDataFrameSource and PushQueueFrameSource: copy the
/// configuration-only part of a frame spec.
void fill_base_spec(const StreamFrameSourceConfig& cfg,
                    uint64_t seq,
                    openuwb::runtime::tx::TxFrameScheduleSpec& out)
{
    out.seq = seq;
    copy_mod_cfg(out.synth.mod_cfg, cfg.mod_cfg);
    // StreamFrameSourceConfig has no append_fcs switch: stream frames keep
    // the builder's default FCS behaviour.
    out.synth.append_fcs = true;
    out.synth.gain_mode = cfg.gain_mode;
    out.synth.amplitude_scale = cfg.amplitude_scale;
    out.synth.sc16_scale = cfg.sc16_scale;
    out.synth.nominal_peak = cfg.nominal_peak;
    out.synth.digital_cfo_hz = cfg.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
}

/// Emit an all-zero idle PSDU of the configured frame size.
void emit_idle_frame(const StreamFrameSourceConfig& cfg,
                     uint64_t seq,
                     openuwb::runtime::tx::TxFrameScheduleSpec& out)
{
    fill_base_spec(cfg, seq, out);
    const size_t total = cfg.psdu_bytes;
    if (out.synth.psdu.capacity() < total)
        out.synth.psdu.reserve(total);
    out.synth.psdu.assign(total, 0);
}

/// Emit one sliced frame from an assembled staging buffer.
///   n      number of payload bytes actually present (header excluded)
///   pad    zero-pad the PSDU to the full configured size
void emit_sliced_frame(const StreamFrameSourceConfig& cfg,
                       uint64_t seq,
                       const uint8_t* payload,
                       size_t n,
                       bool pad,
                       openuwb::runtime::tx::TxFrameScheduleSpec& out)
{
    fill_base_spec(cfg, seq, out);

    const bool hdr = cfg.stream_header;
    const size_t off = hdr ? kStreamHeaderBytes : 0;
    const size_t total = pad
                             ? cfg.psdu_bytes
                             : (hdr ? kStreamHeaderBytes + n : n);

    if (out.synth.psdu.capacity() < total)
        out.synth.psdu.reserve(total);
    out.synth.psdu.resize(total);

    if (hdr) {
        write_le32(out.synth.psdu.data(), static_cast<uint32_t>(seq));
        write_le16(out.synth.psdu.data() + 4, static_cast<uint16_t>(n));
    }
    if (n > 0)
        std::copy(payload, payload + n, out.synth.psdu.begin() + off);
    if (total > off + n)
        std::fill(out.synth.psdu.begin() + off + n, out.synth.psdu.end(), 0);
}

} // namespace detail

using namespace detail;

// ---------------------------------------------------------------------------
// estimate_native_tx_samples
// ---------------------------------------------------------------------------

size_t estimate_native_tx_samples(const openuwb::hrp::tx::ModConfig& cfg,
                                  size_t psdu_bytes,
                                  bool append_fcs,
                                  double native_rate_hz)
{
    if (psdu_bytes > kMaxPsduBytes || !std::isfinite(native_rate_hz))
        return 0;

    std::string ignored;
    if (!validate_mod_cfg(cfg, ignored))
        return 0;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!openuwb::hrp::tx::detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0)
        return 0;

    const size_t wire = psdu_bytes + (append_fcs ? 2u : 0u);
    const size_t work =
        openuwb::hrp::tx::packet_samples_998p4(cfg.sync_repetitions, n_sfd, wire,
                                  cfg.insert_sts, &cfg.pulse);
    if (work == 0)
        return 0;

    uint32_t interp = 0;
    if (support::rate_matches_strict(support::kNativeRate737p28MHz, native_rate_hz,
                                 support::kUhdReadbackRateRelTol)) {
        interp = kResamplerInterp737;
    } else if (support::rate_matches_strict(support::kNativeRate491p52MHz, native_rate_hz,
                                        support::kUhdReadbackRateRelTol)) {
        interp = kResamplerInterp491;
    } else {
        return 0;
    }

    const int64_t num = (static_cast<int64_t>(work) - 1) *
                            static_cast<int64_t>(interp) +
                        static_cast<int64_t>(kResamplerTaps);
    if (num <= 0)
        return 0;
    return static_cast<size_t>(
        (num + static_cast<int64_t>(kResamplerDecim) - 1) /
        static_cast<int64_t>(kResamplerDecim));
}

// ---------------------------------------------------------------------------
// StaticFrameSource
// ---------------------------------------------------------------------------

StaticFrameSource::StaticFrameSource(const StaticFrameSourceConfig& cfg)
    : cfg_(cfg)
{
    hint_ = estimate_native_tx_samples(cfg_.mod_cfg, cfg_.psdu.size(),
                                       cfg_.append_fcs,
                                       kUpperBoundNativeRateHz);
}

bool StaticFrameSource::prepare(std::string& error)
{
    error.clear();
    if (!validate_psdu_size(cfg_.psdu.size(), cfg_.append_fcs, error))
        return false;
    if (!validate_mod_cfg(cfg_.mod_cfg, error))
        return false;
    hint_ = estimate_native_tx_samples(cfg_.mod_cfg, cfg_.psdu.size(),
                                       cfg_.append_fcs,
                                       kUpperBoundNativeRateHz);
    if (hint_ == 0) {
        error = "invalid static frame configuration";
        return false;
    }
    return true;
}

TxFrameStatus StaticFrameSource::next_frame(uint64_t seq,
                                            openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                            std::string& error)
{
    error.clear();
    const size_t n = std::min(cfg_.psdu.size(), kMaxPsduBytes);
    assign_psdu(out.synth.psdu, cfg_.psdu.data(), n);
    out.seq = seq;
    copy_mod_cfg(out.synth.mod_cfg, cfg_.mod_cfg);
    out.synth.append_fcs = cfg_.append_fcs;
    out.synth.gain_mode = cfg_.gain_mode;
    out.synth.amplitude_scale = cfg_.amplitude_scale;
    out.synth.sc16_scale = cfg_.sc16_scale;
    out.synth.nominal_peak = 0.0f;
    out.synth.digital_cfo_hz = cfg_.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
    return TxFrameStatus::Ready;
}

// ---------------------------------------------------------------------------
// DynamicSeqFrameSource
// ---------------------------------------------------------------------------

DynamicSeqFrameSource::DynamicSeqFrameSource(
    const DynamicSeqFrameSourceConfig& cfg)
    : cfg_(cfg)
{
}

size_t DynamicSeqFrameSource::max_native_samples_hint() const
{
    const size_t n =
        std::min(kMaxPsduBytes, std::max<size_t>(cfg_.psdu.size(), 4));
    return estimate_native_tx_samples(cfg_.mod_cfg, n, cfg_.append_fcs,
                                      kUpperBoundNativeRateHz);
}

bool DynamicSeqFrameSource::prepare(std::string& error)
{
    error.clear();
    if (!validate_psdu_size(cfg_.psdu.size(), cfg_.append_fcs, error))
        return false;
    if (!validate_mod_cfg(cfg_.mod_cfg, error))
        return false;
    if (max_native_samples_hint() == 0) {
        error = "invalid dynamic-seq frame configuration";
        return false;
    }
    return true;
}

TxFrameStatus DynamicSeqFrameSource::next_frame(uint64_t seq,
                                                openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                                std::string& error)
{
    error.clear();
    const size_t base_n = std::min(cfg_.psdu.size(), kMaxPsduBytes);
    const size_t n = std::max<size_t>(base_n, 4);
    if (out.synth.psdu.capacity() < n)
        out.synth.psdu.reserve(n);
    out.synth.psdu.resize(n);
    if (base_n > 0)
        std::copy(cfg_.psdu.begin(), cfg_.psdu.begin() + base_n,
                  out.synth.psdu.begin());
    if (n > base_n)
        std::fill(out.synth.psdu.begin() + base_n, out.synth.psdu.end(), 0);

    write_le32(out.synth.psdu.data(), static_cast<uint32_t>(seq));

    out.seq = seq;
    copy_mod_cfg(out.synth.mod_cfg, cfg_.mod_cfg);
    out.synth.append_fcs = cfg_.append_fcs;
    out.synth.gain_mode = cfg_.gain_mode;
    out.synth.amplitude_scale = cfg_.amplitude_scale;
    out.synth.sc16_scale = cfg_.sc16_scale;
    out.synth.nominal_peak = 0.0f;
    out.synth.digital_cfo_hz = cfg_.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
    return TxFrameStatus::Ready;
}

// ---------------------------------------------------------------------------

} // namespace tx
} // namespace runtime
} // namespace openuwb
