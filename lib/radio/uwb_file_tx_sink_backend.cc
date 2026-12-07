/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/radio/file_tx_sink_backend.h>

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace openuwb {
namespace radio {

FileTxSinkBackend::FileTxSinkBackend(const Config& cfg)
    : cfg_(cfg), actual_freq_hz_(cfg.center_freq_hz)
{
}

FileTxSinkBackend::~FileTxSinkBackend()
{
    finalize();
}

bool FileTxSinkBackend::prepare(std::string& error)
{
    std::lock_guard<std::mutex> lk(mutex_);
    error.clear();
    if (cfg_.output_sc16_path.empty()) {
        error = "output_sc16_path must not be empty";
        return false;
    }
    if (!support::is_supported_uhd_native_rate(cfg_.rate_hz)) {
        error = "rate_hz must be 737.28 MS/s or 491.52 MS/s";
        return false;
    }
    if (file_.is_open()) {
        file_.close();
    }
    file_.open(cfg_.output_sc16_path, std::ios::binary | std::ios::trunc);
    if (!file_) {
        error = "cannot open TX sink file: " + cfg_.output_sc16_path;
        return false;
    }
    zero_buf_.assign(65536 * 2, 0);
    prepared_ = true;
    finalized_ = false;
    stop_requested_.store(false, std::memory_order_release);
    cursor_ticks_ = 0;
    first_tx_ticks_ = -1;
    bursts_written_ = 0;
    total_samples_written_ = 0;
    async_counts_ = radio::TxAsyncCounts{};
    return true;
}

bool FileTxSinkBackend::write_zeros(uint64_t count, std::string& error)
{
    uint64_t rem = count;
    while (rem > 0) {
        const uint64_t chunk = std::min<uint64_t>(rem, 65536);
        file_.write(reinterpret_cast<const char*>(zero_buf_.data()),
                    static_cast<std::streamsize>(chunk * 2 * sizeof(int16_t)));
        if (!file_) {
            error = "write error padding zeros to TX sink file";
            return false;
        }
        rem -= chunk;
        cursor_ticks_ += static_cast<int64_t>(chunk);
        total_samples_written_ += chunk;
    }
    return true;
}

radio::BurstStatus FileTxSinkBackend::send_burst(const TxSendRequest& req,
                                                TxSendResult& out)
{
    out = TxSendResult{};
    out.schedule_index = req.schedule_index;
    out.tx_ticks = req.tx_ticks;
    out.samples_requested = req.total_samples;

    std::lock_guard<std::mutex> lk(mutex_);
    if (!prepared_ || !file_.is_open()) {
        out.status = radio::BurstStatus::BackendError;
        out.error = "file tx sink not prepared";
        return out.status;
    }
    if (stop_requested_.load(std::memory_order_acquire)) {
        out.status = radio::BurstStatus::StopDuringIo;
        out.error = "stop requested";
        return out.status;
    }
    if (req.fragment_count == 0 || req.channel_count == 0) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "empty fragments or zero channels";
        return out.status;
    }

    if (first_tx_ticks_ < 0) {
        first_tx_ticks_ = req.timed ? req.tx_ticks : 0;
    }

    if (req.timed) {
        if (req.tx_ticks < cursor_ticks_) {
            out.status = radio::BurstStatus::LateCommand;
            out.error = "tx_ticks behind file stream cursor";
            ++async_counts_.time_error;
            return out.status;
        }
        const uint64_t gap = static_cast<uint64_t>(req.tx_ticks - cursor_ticks_);
        if (gap > 0 && !write_zeros(gap, out.error)) {
            out.status = radio::BurstStatus::BackendError;
            return out.status;
        }
    }

    uint64_t sent = 0;
    for (size_t i = 0; i < req.fragment_count; ++i) {
        uint64_t count = 0;
        const int16_t* ch0 = nullptr;
        if (req.channel_count == 1 && req.fragments) {
            count = req.fragments[i].count;
            ch0 = req.fragments[i].tx_data;
        } else if (req.multi_fragments) {
            count = req.multi_fragments[i].count;
            ch0 = req.multi_fragments[i].tx_data[0];
        }
        if (!ch0 || count == 0) {
            out.status = radio::BurstStatus::BrokenChain;
            out.error = "invalid fragment data";
            return out.status;
        }
        file_.write(reinterpret_cast<const char*>(ch0),
                    static_cast<std::streamsize>(count * 2 * sizeof(int16_t)));
        if (!file_) {
            out.status = radio::BurstStatus::BackendError;
            out.error = "write failed on TX sink file";
            return out.status;
        }
        sent += count;
        cursor_ticks_ += static_cast<int64_t>(count);
        total_samples_written_ += count;
    }

    ++bursts_written_;
    ++async_counts_.ack;
    out.samples_sent = sent;
    out.wire_samples_requested = req.total_samples * req.channel_count;
    out.wire_samples_sent = sent * req.channel_count;
    out.status = radio::BurstStatus::Ok;
    return out.status;
}

bool FileTxSinkBackend::wait_burst_ack(uint64_t /*schedule_index*/,
                                       uint64_t /*wait_ms*/,
                                       radio::BurstStatus& out_status,
                                       std::string& error)
{
    error.clear();
    out_status = radio::BurstStatus::Ok;
    return true;
}

radio::BurstStatus FileTxSinkBackend::tune_channel(size_t logical_channel,
                                                  double hz,
                                                  double& actual_hz,
                                                  std::string& error)
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (logical_channel != 0) {
        error = "file sink only tracks channel 0";
        return radio::BurstStatus::BackendError;
    }
    actual_freq_hz_ = hz;
    actual_hz = hz;
    return radio::BurstStatus::Ok;
}

int64_t FileTxSinkBackend::device_time_ticks() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return cursor_ticks_;
}

radio::TxAsyncCounts FileTxSinkBackend::tx_async_counts() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return async_counts_;
}

void FileTxSinkBackend::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
}

bool FileTxSinkBackend::stop_requested() const
{
    return stop_requested_.load(std::memory_order_acquire);
}

void FileTxSinkBackend::finalize()
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (!prepared_ || finalized_)
        return;
    finalized_ = true;
    if (file_.is_open()) {
        std::string err;
        if (cfg_.trailing_zeros_samples > 0) {
            write_zeros(cfg_.trailing_zeros_samples, err);
        }
        file_.flush();
        file_.close();
    }
    if (cfg_.write_metadata_json) {
        std::ofstream mf(cfg_.output_sc16_path + ".json", std::ios::trunc);
        if (mf) {
            mf << std::fixed << std::setprecision(1)
               << "{\n"
               << "  \"format\": \"sc16\",\n"
               << "  \"sample_rate_hz\": " << cfg_.rate_hz << ",\n"
               << "  \"center_freq_hz\": " << actual_freq_hz_ << ",\n"
               << "  \"bursts_written\": " << bursts_written_ << ",\n"
               << "  \"first_tx_ticks\": " << first_tx_ticks_ << ",\n"
               << "  \"total_samples\": " << total_samples_written_ << "\n"
               << "}\n";
        }
    }
}

uint64_t FileTxSinkBackend::total_samples_written() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return total_samples_written_;
}

} // namespace radio
} // namespace openuwb
