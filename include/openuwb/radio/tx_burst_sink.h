/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure TX radio burst backend contract (UHD-free).
 * Supports single- and multi-channel timed or untimed (stream_now) SC16
 * bursts without coupling to RX-before-TX monostatic echo constraints.
 */
#pragma once

#include <openuwb/radio/trx_echo_backend.h>
#include <openuwb/radio/echo_multitx.h>
#include <openuwb/radio/uhd_config.h>
#include <openuwb/radio/radio_device_config.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

struct TxBurstConfig {
    std::string device_args;
    double rate_hz = support::kNativeRate737p28MHz;
    double rate_tol_rel = support::kUhdReadbackRateRelTol;
    std::string clock_source = "internal";
    std::string time_source = "internal";
    std::vector<radio::UhdTxChannelConfig> channels;
    double send_timeout_s = 0.2;
    uint64_t max_fragment_size = 65536;
    bool timed_mode = true;
    // Optional multi-device / multi-rate controls (safe defaults keep the
    // historical native-rate behaviour bit-exact when left at 0/false).
    RadioDeviceModel device_model = RadioDeviceModel::AutoDetect;
    double master_clock_rate_hz = 0.0; // 0 = device default
    bool allow_rate_coercion = false;  // false = strict read-back, fail closed
    RadioTransportTuning transport;
};

inline bool validate_tx_burst_config(const TxBurstConfig& cfg,
                                     std::string* error = nullptr)
{
    auto fail = [&](const char* msg) {
        if (error)
            *error = msg;
        return false;
    };
    // The radio layer accepts any finite positive rate; hardware read-back
    // strictness (and the resampler-rate whitelist in dsp/phy/runtime) is
    // enforced elsewhere.
    if (!std::isfinite(cfg.rate_hz) || !(cfg.rate_hz > 0.0))
        return fail("rate_hz must be finite and > 0");
    if (!(cfg.rate_tol_rel > 0.0) || !std::isfinite(cfg.rate_tol_rel))
        return fail("rate_tol_rel must be finite and > 0");
    if (!(cfg.send_timeout_s > 0.0) || !std::isfinite(cfg.send_timeout_s))
        return fail("send_timeout_s must be finite and > 0");
    if (cfg.max_fragment_size == 0)
        return fail("max_fragment_size must be > 0");
    if (cfg.channels.empty() || cfg.channels.size() > radio::kEchoMaxTxChannels)
        return fail("channels size must be in 1..4");

    RadioDeviceOptions opts;
    opts.device_model = cfg.device_model;
    opts.master_clock_rate_hz = cfg.master_clock_rate_hz;
    opts.allow_rate_coercion = cfg.allow_rate_coercion;
    opts.transport = cfg.transport;
    std::string dev_err;
    if (!validate_radio_device_options(opts, &dev_err)) {
        if (error)
            *error = dev_err;
        return false;
    }

    for (size_t i = 0; i < cfg.channels.size(); ++i) {
        const auto& c = cfg.channels[i];
        if (!std::isfinite(c.center_freq_hz) || c.center_freq_hz < 0.0)
            return fail("channel center_freq_hz must be finite and >= 0");
        if (!std::isfinite(c.gain_db) || c.gain_db > 120.0)
            return fail("channel gain_db must be finite and <= 120");
        for (size_t j = i + 1; j < cfg.channels.size(); ++j) {
            if (cfg.channels[j].channel == c.channel)
                return fail("duplicate TX physical channel");
        }
    }
    return true;
}

struct TxSendRequest {
    uint64_t schedule_index = 0;
    bool timed = true;
    int64_t tx_ticks = 0;
    uint64_t total_samples = 0; // per channel
    size_t channel_count = 1;
    const radio::BurstFragment* fragments = nullptr;
    const radio::TxBurstFragment* multi_fragments = nullptr;
    size_t fragment_count = 0;
};

struct TxSendResult {
    uint64_t schedule_index = 0;
    radio::BurstStatus status = radio::BurstStatus::BackendError;
    int64_t tx_ticks = -1;
    uint64_t samples_requested = 0;
    uint64_t samples_sent = 0;
    uint64_t wire_samples_requested = 0;
    uint64_t wire_samples_sent = 0;
    uint64_t reissues = 0;
    std::string error;
};

class ITxBurstSink {
public:
    virtual ~ITxBurstSink() = default;

    virtual bool prepare(std::string& error) = 0;
    virtual radio::BurstStatus send_burst(const TxSendRequest& req,
                                         TxSendResult& out) = 0;
    virtual bool wait_burst_ack(uint64_t schedule_index,
                                uint64_t wait_ms,
                                radio::BurstStatus& out_status,
                                std::string& error) = 0;
    virtual radio::BurstStatus tune_channel(size_t logical_channel,
                                           double hz,
                                           double& actual_hz,
                                           std::string& error) = 0;
    virtual int64_t device_time_ticks() const = 0;
    virtual radio::TxAsyncCounts tx_async_counts() const = 0;
    virtual void request_stop() = 0;
    virtual bool stop_requested() const = 0;

    // Device capabilities (UHD-free description).  Real backends override
    // with the prepared device truth; fakes/files keep the neutral default.
    virtual RadioDeviceCapabilities capabilities() const
    {
        return RadioDeviceCapabilities{};
    }
};

} // namespace radio
} // namespace openuwb
