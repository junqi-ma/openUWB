/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD-backed ITxBurstSink implementation (requires UWB_HAVE_UHD).
 */
#pragma once

#ifndef UWB_HAVE_UHD
#error "uhd_tx_backend.h requires UHD support (UWB_HAVE_UHD)."
#endif

#include <openuwb/support/api.h>
#include <openuwb/radio/tx_burst_sink.h>

#include <atomic>
#include <memory>
#include <string>

namespace openuwb {
namespace radio {

namespace detail {
class UhdDeviceSession;
} // namespace detail

class UWB_API UhdTxBurstSink : public ITxBurstSink {
public:
    explicit UhdTxBurstSink(const TxBurstConfig& cfg);
    UhdTxBurstSink(const TxBurstConfig& cfg,
                   std::shared_ptr<detail::UhdDeviceSession> session);
    ~UhdTxBurstSink() override;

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
    RadioDeviceCapabilities capabilities() const override;

    double center_freq_hz(size_t logical_channel = 0) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    TxBurstConfig cfg_;
    std::shared_ptr<detail::UhdDeviceSession> shared_session_;
    std::atomic<bool> stop_requested_{ false };
};

} // namespace radio
} // namespace openuwb
