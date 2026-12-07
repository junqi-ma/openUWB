/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Deterministic allocation-tolerant CI backend for ITxBurstBackend.
 */
#pragma once

#include <openuwb/radio/tx_burst_backend.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

class FakeTxBackend : public ITxBurstBackend {
public:
    struct Config {
        uint64_t max_io_chunk = 0;
        int64_t device_time_start = 0;
        int64_t device_time_auto_advance = 0;
        size_t channel_count = 1;
        std::map<uint64_t, radio::BurstStatus> faults;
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

    FakeTxBackend() : FakeTxBackend(Config{}) {}
    explicit FakeTxBackend(const Config& cfg)
        : cfg_(cfg), device_ticks_(cfg.device_time_start)
    {
        channel_freqs_.assign(std::max<size_t>(1, cfg_.channel_count), 6489.6e6);
    }

    bool prepare(std::string& error) override
    {
        std::lock_guard<std::mutex> lk(mutex_);
        error.clear();
        prepared_ = true;
        stop_requested_.store(false, std::memory_order_release);
        device_ticks_.store(cfg_.device_time_start, std::memory_order_relaxed);
        records_.clear();
        consumed_faults_.clear();
        async_counts_ = radio::TxAsyncCounts{};
        return true;
    }

    radio::BurstStatus send_burst(const TxSendRequest& req,
                                 TxSendResult& out) override
    {
        out = TxSendResult{};
        out.schedule_index = req.schedule_index;
        out.tx_ticks = req.tx_ticks;
        out.samples_requested = req.total_samples;

        std::lock_guard<std::mutex> lk(mutex_);
        if (!prepared_) {
            out.status = radio::BurstStatus::BackendError;
            out.error = "backend not prepared";
            return out.status;
        }
        if (stop_requested_.load(std::memory_order_acquire)) {
            out.status = radio::BurstStatus::StopDuringIo;
            out.error = "stop requested";
            return out.status;
        }
        if (req.channel_count == 0 || req.channel_count > radio::kEchoMaxTxChannels ||
            req.fragment_count == 0) {
            out.status = radio::BurstStatus::BrokenChain;
            out.error = "invalid channel or fragment count";
            return out.status;
        }

        auto fit = cfg_.faults.find(req.schedule_index);
        if (fit != cfg_.faults.end() &&
            consumed_faults_.find(req.schedule_index) == consumed_faults_.end()) {
            consumed_faults_[req.schedule_index] = true;
            out.status = fit->second;
            out.error = radio::burst_status_to_string(out.status);
            if (out.status == radio::BurstStatus::LateCommand) {
                ++async_counts_.time_error;
            } else {
                ++async_counts_.underflow;
            }
            return out.status;
        }

        if (req.timed && req.tx_ticks <= device_ticks_.load(std::memory_order_relaxed)) {
            out.status = radio::BurstStatus::LateCommand;
            out.error = "tx_ticks <= device_time";
            ++async_counts_.time_error;
            return out.status;
        }

        FakeTxRecord rec;
        rec.schedule_index = req.schedule_index;
        rec.timed = req.timed;
        rec.tx_ticks = req.tx_ticks;
        rec.samples_requested = req.total_samples;
        rec.channel_count = req.channel_count;
        rec.stitched_ch.resize(req.channel_count);

        uint64_t total_sent = 0;
        uint64_t reissues = 0;

        for (size_t i = 0; i < req.fragment_count; ++i) {
            uint64_t count = 0;
            unsigned flags = 0;
            if (req.channel_count == 1 && req.fragments) {
                count = req.fragments[i].count;
                flags = req.fragments[i].flags;
            } else if (req.multi_fragments) {
                count = req.multi_fragments[i].count;
                flags = req.multi_fragments[i].flags;
            } else {
                out.status = radio::BurstStatus::BrokenChain;
                out.error = "missing fragment pointer";
                return out.status;
            }
            if (count == 0) {
                out.status = radio::BurstStatus::BrokenChain;
                out.error = "zero-length fragment";
                return out.status;
            }
            if (i == 0) {
                if (!(flags & radio::kFlagStartOfBurst) ||
                    (req.timed && !(flags & radio::kFlagTimeSpec))) {
                    out.status = radio::BurstStatus::BrokenChain;
                    out.error = "first fragment missing SOB/time_spec";
                    return out.status;
                }
            }
            if (i + 1 == req.fragment_count && !(flags & radio::kFlagEndOfBurst)) {
                out.status = radio::BurstStatus::BrokenChain;
                out.error = "last fragment missing EOB";
                return out.status;
            }

            uint64_t off = 0;
            while (off < count) {
                const uint64_t chunk = (cfg_.max_io_chunk > 0)
                    ? std::min(cfg_.max_io_chunk, count - off)
                    : (count - off);
                if (off > 0 || chunk < count) {
                    ++reissues;
                }
                rec.flags.push_back(static_cast<uint8_t>(flags));
                for (size_t c = 0; c < req.channel_count; ++c) {
                    const int16_t* ptr = (req.channel_count == 1 && req.fragments)
                        ? req.fragments[i].tx_data
                        : req.multi_fragments[i].tx_data[c];
                    if (!ptr) {
                        out.status = radio::BurstStatus::BrokenChain;
                        out.error = "null tx_data";
                        return out.status;
                    }
                    const int16_t* s = ptr + 2 * off;
                    rec.stitched_ch[c].insert(rec.stitched_ch[c].end(), s, s + 2 * chunk);
                }
                off += chunk;
                total_sent += chunk;
            }
        }

        if (total_sent != req.total_samples) {
            out.status = radio::BurstStatus::BrokenChain;
            out.error = "fragment sum != total_samples";
            return out.status;
        }

        ++async_counts_.ack;
        if (cfg_.device_time_auto_advance > 0) {
            device_ticks_.fetch_add(cfg_.device_time_auto_advance,
                                     std::memory_order_relaxed);
        }

        out.samples_sent = total_sent;
        out.wire_samples_requested = req.total_samples * req.channel_count;
        out.wire_samples_sent = total_sent * req.channel_count;
        out.reissues = reissues;
        out.status = (reissues > 0) ? radio::BurstStatus::PartialHandled
                                    : radio::BurstStatus::Ok;

        rec.samples_sent = total_sent;
        rec.reissues = reissues;
        rec.status = out.status;
        records_.push_back(std::move(rec));
        return out.status;
    }

    bool wait_burst_ack(uint64_t /*schedule_index*/,
                        uint64_t /*wait_ms*/,
                        radio::BurstStatus& out_status,
                        std::string& error) override
    {
        error.clear();
        out_status = radio::BurstStatus::Ok;
        return true;
    }

    radio::BurstStatus tune_channel(size_t logical_channel,
                                   double hz,
                                   double& actual_hz,
                                   std::string& error) override
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (logical_channel >= channel_freqs_.size()) {
            error = "channel out of range";
            return radio::BurstStatus::BackendError;
        }
        channel_freqs_[logical_channel] = hz;
        actual_hz = hz;
        return radio::BurstStatus::Ok;
    }

    int64_t device_time_ticks() const override
    {
        return device_ticks_.load(std::memory_order_relaxed);
    }

    void set_device_time(int64_t ticks)
    {
        device_ticks_.store(ticks, std::memory_order_relaxed);
    }

    radio::TxAsyncCounts tx_async_counts() const override
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return async_counts_;
    }

    void request_stop() override
    {
        stop_requested_.store(true, std::memory_order_release);
    }

    bool stop_requested() const override
    {
        return stop_requested_.load(std::memory_order_acquire);
    }

    std::vector<FakeTxRecord> records() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return records_;
    }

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
