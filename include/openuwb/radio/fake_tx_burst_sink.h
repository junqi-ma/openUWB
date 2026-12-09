/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Deterministic allocation-tolerant CI backend for ITxBurstSink.
 *
 * Declarations only: the implementation lives in
 * lib/radio/fake_tx_burst_sink.cc and is compiled into openuwb_radio so the
 * heavy body no longer inflates every QA TU that includes this header.
 * This header stays excluded from the install tree (see
 * include/openuwb/CMakeLists.txt): it is a QA instrument, not public API.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/radio/tx_burst_sink.h>

#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

class UWB_API FakeTxBurstSink : public ITxBurstSink {
public:
    struct Config {
        uint64_t max_io_chunk = 0;
        int64_t device_time_start = 0;
        int64_t device_time_auto_advance = 0;
        size_t channel_count = 1;
        std::map<uint64_t, radio::BurstStatus> faults;
        // Capability report (QA only; no hardware involved).
        RadioDeviceModel device_model = RadioDeviceModel::Generic;
        double sample_rate_hz = 0.0;
        double master_clock_rate_hz = 0.0;
    };

    struct FakeTxRecord {
        uint64_t schedule_index = 0;
        bool timed = true;
        int64_t tx_ticks = 0;
        radio::BurstStatus status = radio::BurstStatus::Ok;
        uint64_t samples_requested = 0;
        uint64_t samples_sent = 0;
        uint64_t reissues = 0;
        size_t channel_count = 1;
        std::vector<uint8_t> flags;
        std::vector<std::vector<int16_t>> stitched_ch;
        std::string error;
    };

    FakeTxBurstSink();
    explicit FakeTxBurstSink(const Config& cfg);
    ~FakeTxBurstSink() override;

    bool prepare(std::string& error) override;
    radio::BurstStatus send_burst(const TxSendRequest& req,
                                 TxSendResult& out) override;
    bool wait_burst_ack(uint64_t schedule_index,
                        uint64_t wait_ms,
                        radio::BurstStatus& out_status,
                        std::string& error) override;
    radio::BurstStatus tune_channel(size_t logical_channel,
                                   double hz,
                                   double& actual_hz,
                                   std::string& error) override;
    int64_t device_time_ticks() const override;
    void set_device_time(int64_t ticks);
    radio::TxAsyncCounts tx_async_counts() const override;
    void request_stop() override;
    bool stop_requested() const override;
    RadioDeviceCapabilities capabilities() const override;

    std::vector<FakeTxRecord> records() const;

private:
    Config cfg_;
    mutable std::mutex mutex_;
    bool prepared_ = false;
    std::atomic<bool> stop_requested_{ false };
    std::atomic<int64_t> device_ticks_{ 0 };
    std::vector<double> channel_freqs_;
    std::vector<FakeTxRecord> records_;
    std::map<uint64_t, bool> consumed_faults_;
    radio::TxAsyncCounts async_counts_;
};

} // namespace radio
} // namespace openuwb
