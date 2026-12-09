/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX frame sources (openuwb_runtime_tx).
 *
 * A openuwb::hrp::tx::FrameSynthSpec is the pure PHY description of one
 * frame; TxFrameScheduleSpec adds the runtime scheduling/RF fields (seq, PRI
 * and frequency overrides).  An ITxFrameSource is a pull model that fills the
 * next schedule spec; it owns its input (file, stdin, UDP, push queue, JSONL
 * schedule) and never touches the radio backend.
 *
 * Contract for every implementation:
 *   - next_frame() reuses out.synth.psdu / out.synth.mod_cfg storage; it must
 *     not allocate on the steady-state hot path after prepare();
 *   - Ready returns a spec with a valid mod_cfg and PSDU bytes;
 *   - SkipSlot means "emit nothing this slot" (underrun policy Skip);
 *   - EndOfStream means the input is exhausted and will not resume;
 *   - Error carries a human-readable message; the pipeline stops.
 *
 * The header intentionally depends on phy_hrp only through the existing
 * ModConfig vocabulary; it never includes a radio or UHD header.
 */
#pragma once

#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/phy/hrp/tx/pulse.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/support/api.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace tx {

/// One frame to synthesize plus the Layer-2 scheduling/RF overrides.
struct TxFrameScheduleSpec {
    openuwb::hrp::tx::FrameSynthSpec synth;
    uint64_t seq = 0;
    int64_t pri_ticks_override = 0;       // <= 0 keeps the global PRI
    double center_freq_hz_override = 0.0; // <= 0 keeps the current frequency
};

enum class TxFrameStatus : uint8_t {
    Ready = 0,
    SkipSlot = 1,
    EndOfStream = 2,
    Error = 3,
};

enum class TxUnderrunPolicy : uint8_t {
    Block = 0, // wait for new data, then re-anchor the scheduling grid
    Skip = 1,  // skip the current slot
    Idle = 2,  // emit a preset idle/heartbeat frame to keep the link locked
    Stop = 3,  // gracefully stop the pipeline
};

class UWB_API ITxFrameSource {
public:
    virtual ~ITxFrameSource() = default;

    /// True only for the frozen single-frame loop, which keeps the original
    /// zero-copy single-buffer path and starts no synthesis thread.
    virtual bool is_static() const = 0;

    /// Upper bound on native SC16 samples for any frame this source can emit.
    virtual size_t max_native_samples_hint() const = 0;

    /// Open files/sockets and allocate scratch.  Called once before the
    /// pipeline starts; safe to call again after request_stop().
    virtual bool prepare(std::string& error) = 0;

    virtual TxFrameStatus next_frame(uint64_t seq,
                                     TxFrameScheduleSpec& out,
                                     std::string& error) = 0;

    virtual void request_stop() {}
    virtual bool stop_requested() const { return false; }
};

/// High-level native sample estimate for one frame configuration.
UWB_API size_t estimate_native_tx_samples(const openuwb::hrp::tx::ModConfig& cfg,
                                          size_t psdu_bytes,
                                          bool append_fcs,
                                          double native_rate_hz);

// ---------------------------------------------------------------------------
// StaticFrameSource: one frozen frame looped forever (legacy default path).
// ---------------------------------------------------------------------------
struct StaticFrameSourceConfig {
    openuwb::hrp::tx::ModConfig mod_cfg;
    std::vector<uint8_t> psdu;
    bool append_fcs = true;
    hrp::tx::GainMode gain_mode = hrp::tx::GainMode::AutoPeak;
    float amplitude_scale = 1.0f;
    float sc16_scale = 0.0f;
    double digital_cfo_hz = 0.0;
};

class UWB_API StaticFrameSource : public ITxFrameSource {
public:
    explicit StaticFrameSource(const StaticFrameSourceConfig& cfg);

    bool is_static() const override { return true; }
    size_t max_native_samples_hint() const override { return hint_; }
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;

private:
    StaticFrameSourceConfig cfg_;
    size_t hint_ = 0;
};

// ---------------------------------------------------------------------------
// DynamicSeqFrameSource: legacy --dynamic-seq (first 4 PSDU bytes = seq).
// ---------------------------------------------------------------------------
struct DynamicSeqFrameSourceConfig {
    openuwb::hrp::tx::ModConfig mod_cfg;
    std::vector<uint8_t> psdu;
    bool append_fcs = true;
    hrp::tx::GainMode gain_mode = hrp::tx::GainMode::FixedNominal;
    float amplitude_scale = 1.0f;
    float sc16_scale = 0.0f;
    double digital_cfo_hz = 0.0;
};

class UWB_API DynamicSeqFrameSource : public ITxFrameSource {
public:
    explicit DynamicSeqFrameSource(const DynamicSeqFrameSourceConfig& cfg);

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override;
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;

private:
    DynamicSeqFrameSourceConfig cfg_;
};

// ---------------------------------------------------------------------------
// StreamDataFrameSource: file / stdin / UDP payload slicing.
// ---------------------------------------------------------------------------
enum class TxStreamInput : uint8_t {
    File = 0,
    Stdin = 1,
    Udp = 2,
    PushQueue = 3,
};

struct StreamFrameSourceConfig {
    TxStreamInput input = TxStreamInput::File;
    std::string path;                    // File
    std::string udp_bind = "0.0.0.0";    // Udp
    uint16_t udp_port = 0;               // Udp

    size_t psdu_bytes = 16;   // payload bytes per frame (1..125)
    bool stream_header = false; // prepend 4B seq + 2B len/flags to the PSDU
    bool pad_short_tail = true; // zero-pad the final short frame
    TxUnderrunPolicy underrun = TxUnderrunPolicy::Block;
    size_t queue_depth = 64;  // PushQueue / UDP backlog bound

    openuwb::hrp::tx::ModConfig mod_cfg;
    hrp::tx::GainMode gain_mode = hrp::tx::GainMode::FixedNominal;
    float amplitude_scale = 1.0f;
    float sc16_scale = 0.0f;
    float nominal_peak = 0.0f;
    double digital_cfo_hz = 0.0;
};

class UWB_API StreamDataFrameSource : public ITxFrameSource {
public:
    explicit StreamDataFrameSource(const StreamFrameSourceConfig& cfg);
    ~StreamDataFrameSource() override;

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override;
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;
    void request_stop() override;
    bool stop_requested() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ---------------------------------------------------------------------------
// PushQueueFrameSource: thread-safe bounded byte queue for C++ producers.
// ---------------------------------------------------------------------------
class UWB_API PushQueueFrameSource : public ITxFrameSource {
public:
    explicit PushQueueFrameSource(const StreamFrameSourceConfig& cfg);
    ~PushQueueFrameSource() override;

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override;
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;
    void request_stop() override;
    bool stop_requested() const override;

    /// Producer API.  Returns false when the queue is full (back-pressure).
    bool push_bytes(const uint8_t* data, size_t len, std::string& error);
    /// Signal end-of-stream to the consumer thread.
    void close_input();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ---------------------------------------------------------------------------
// ScheduleFrameSource: CLI rotation lists + JSONL / control-stream overrides.
// ---------------------------------------------------------------------------
struct TxScheduleConfig {
    openuwb::hrp::tx::ModConfig base_mod_cfg;
    std::vector<uint8_t> base_psdu;
    bool append_fcs = true;

    // CLI rotation lists.  A non-empty list is indexed with
    // step % size; empty lists keep the base value.
    std::vector<size_t> code_seq;
    std::vector<size_t> sync_seq;
    std::vector<std::string> sfd_seq;
    std::vector<uint8_t> sts_seq;
    std::vector<size_t> psdu_bytes_seq;
    std::vector<float> amplitude_scale_seq;
    std::vector<double> cfo_hz_seq;
    std::vector<double> pri_ms_seq;

    // JSONL file: one incremental override object per line.  Applied on top
    // of the CLI rotation result.  An empty path disables file scheduling.
    std::string schedule_file;
    bool loop = true;

    // Phase 3 live control streams.  Both speak the same one-JSON-object-
    // per-line vocabulary as schedule_file; a control line overrides the
    // current step for the next frame only.
    bool control_stdin = false;
    std::string control_udp_bind = "0.0.0.0";
    uint16_t control_udp_port = 0;

    hrp::tx::GainMode gain_mode = hrp::tx::GainMode::FixedNominal;
    float base_amplitude_scale = 1.0f;
    float base_sc16_scale = 0.0f;
    float base_nominal_peak = 0.0f;
    double base_digital_cfo_hz = 0.0;
    double native_rate_hz = 737280000.0;
};

class UWB_API ScheduleFrameSource : public ITxFrameSource {
public:
    explicit ScheduleFrameSource(const TxScheduleConfig& cfg);
    ~ScheduleFrameSource() override;

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override { return hint_; }
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;
    void request_stop() override;
    bool stop_requested() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    size_t hint_ = 0;
};

// ---------------------------------------------------------------------------
// CompositeFrameSource: payload bytes from one source, PHY/RF overrides from
// another.  The schedule source's PSDU is ignored; only its mod_cfg, gain and
// timing fields are applied.
// ---------------------------------------------------------------------------
class UWB_API CompositeFrameSource : public ITxFrameSource {
public:
    CompositeFrameSource(std::shared_ptr<ITxFrameSource> payload,
                         std::shared_ptr<ITxFrameSource> schedule);
    ~CompositeFrameSource() override;

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override;
    bool prepare(std::string& error) override;
    TxFrameStatus next_frame(uint64_t seq,
                             TxFrameScheduleSpec& out,
                             std::string& error) override;
    void request_stop() override;
    bool stop_requested() const override;

private:
    std::shared_ptr<ITxFrameSource> payload_;
    std::shared_ptr<ITxFrameSource> schedule_;
    size_t hint_ = 0;
};

} } // namespace runtime::tx
} // namespace openuwb
