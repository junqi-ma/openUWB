/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Offline file sink backend implementing ITxBurstSink.
 * Writes channel-0 SC16 samples into a continuous .sc16 file with zero-padded
 * inter-burst gaps matching tx_ticks so openuwb_rx --replay can demodulate
 * the exact generated stream.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/radio/tx_burst_sink.h>

#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

class UWB_API FileTxBurstSink : public ITxBurstSink {
public:
    struct Config {
        std::string output_sc16_path;
        double rate_hz = support::kNativeRate737p28MHz;
        double center_freq_hz = 6489.6e6;
        uint64_t trailing_zeros_samples = 4096;
        bool write_metadata_json = true;
    };

    explicit FileTxBurstSink(const Config& cfg);
    ~FileTxBurstSink() override;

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
    radio::TxAsyncCounts tx_async_counts() const override;
    void request_stop() override;
    bool stop_requested() const override;

    void finalize();
    uint64_t total_samples_written() const;

private:
    bool write_zeros(uint64_t count, std::string& error);

    Config cfg_;
    mutable std::mutex mutex_;
    std::ofstream file_;
    bool prepared_ = false;
    bool finalized_ = false;
    std::atomic<bool> stop_requested_{ false };
    int64_t cursor_ticks_ = 0;
    int64_t first_tx_ticks_ = -1;
    uint64_t bursts_written_ = 0;
    uint64_t total_samples_written_ = 0;
    double actual_freq_hz_ = 0.0;
    radio::TxAsyncCounts async_counts_;
    std::vector<int16_t> zero_buf_;
};

} // namespace radio
} // namespace openuwb
