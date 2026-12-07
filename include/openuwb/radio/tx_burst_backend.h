/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure TX radio burst backend contract (UHD-free).
 * Supports single- and multi-channel timed or untimed (stream_now) SC16
 * bursts without coupling to RX-before-TX monostatic echo constraints.
 */
#pragma once

#include <openuwb/radio/echo_burst_backend.h>
#include <openuwb/radio/echo_multitx.h>
#include <openuwb/radio/uhd_backend_config.h>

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
};

inline bool validate_tx_burst_config(const TxBurstConfig& cfg,
                                     std::string* error = nullptr)
{
    auto fail = [&](const char* msg) {
        if (error)
            *error = msg;
        return false;
    };
    if (!support::is_supported_uhd_native_rate(cfg.rate_hz))
        return fail("rate_hz must be 737.28 MS/s or 491.52 MS/s");
    if (!(cfg.rate_tol_rel > 0.0) || !std::isfinite(cfg.rate_tol_rel))
        return fail("rate_tol_rel must be finite and > 0");
    if (!(cfg.send_timeout_s > 0.0) || !std::isfinite(cfg.send_timeout_s))
        return fail("send_timeout_s must be finite and > 0");
    if (cfg.max_fragment_size == 0)
        return fail("max_fragment_size must be > 0");
    if (cfg.channels.empty() || cfg.channels.size() > radio::kEchoMaxTxChannels)
        return fail("channels size must be in 1..4");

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

class ITxBurstBackend {
public:
    virtual ~ITxBurstBackend() = default;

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
};

} // namespace radio
} // namespace openuwb
