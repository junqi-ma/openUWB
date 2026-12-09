/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unified complex CIR output sinks shared by openuwb_radar and openuwb_rx.
 * Supports non-blocking UCR5 UDP streaming (compatible with cir_udp_recv.py)
 * and asynchronous .ucr4 + .jsonl file recording.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/common/cir_record.h>

#include <atomic>
#include <openuwb/support/condition_variable.h>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

class UWB_API ICirSink {
public:
    virtual ~ICirSink() = default;
    virtual bool emit(const cir::CirRecord& rec) = 0;
    virtual void flush() {}
};

struct CirSinkStats {
    uint64_t emitted = 0;
    uint64_t dropped = 0;
    uint64_t errors = 0;
};

/// Encode one CirRecord into a 64-byte UCR5 header + block-floating SC16
/// complex I/Q payload (compatible with tools/radar/cir_udp_recv.py).
UWB_API bool encode_ucr5_datagram(const cir::CirRecord& rec,
                                  std::vector<uint8_t>& out_buf);

/// Non-blocking UCR5 UDP sink backed by a bounded async queue thread.
class UWB_API Ucr5UdpCirSink : public ICirSink {
public:
    Ucr5UdpCirSink(const std::string& host,
                   uint16_t port,
                   size_t max_queue = 1024);
    ~Ucr5UdpCirSink() override;

    bool open(std::string& error);
    void close();

    bool emit(const cir::CirRecord& rec) override;
    void flush() override;
    CirSinkStats stats() const;

private:
    void worker_loop();

    std::string host_;
    uint16_t port_ = 0;
    size_t max_queue_ = 1024;
    int sock_fd_ = -1;
    std::vector<uint8_t> addr_storage_;
    size_t addr_len_ = 0;

    mutable std::mutex mutex_;
    support::ConditionVariable cv_;
    std::deque<std::vector<uint8_t>> queue_;
    bool stopping_ = false;
    bool open_ = false;
    bool busy_ = false;
    std::atomic<bool> accepting_{ false };
    std::atomic<size_t> queued_count_{ 0 };
    std::thread worker_;
    std::atomic<uint64_t> emitted_{ 0 };
    std::atomic<uint64_t> dropped_{ 0 };
    std::atomic<uint64_t> errors_{ 0 };
};

/// Asynchronous file sink writing concatenated UCR5 datagrams (.ucr4) and
/// per-record JSONL index (.jsonl).
class UWB_API FileCirSink : public ICirSink {
public:
    explicit FileCirSink(const std::string& prefix, size_t max_queue = 2048);
    ~FileCirSink() override;

    bool open(std::string& error);
    void close();

    bool emit(const cir::CirRecord& rec) override;
    void flush() override;
    CirSinkStats stats() const;

private:
    struct QueuedItem {
        std::vector<uint8_t> datagram;
        uint64_t seq_id = 0;
        uint8_t status = 0;
        uint16_t tap_count = 0;
        size_t peak_tap = 0;
        float peak_abs = 0.0f;
        double freq_hz = 0.0;
        double freq_offset_hz = 0.0;
        int64_t cir_axis_origin = -1;
        int32_t jam_delay_native = 0;
    };

    void worker_loop();

    std::string prefix_;
    size_t max_queue_ = 2048;
    std::ofstream ucr4_;
    std::ofstream jsonl_;
    uint64_t byte_offset_ = 0;

    mutable std::mutex mutex_;
    support::ConditionVariable cv_;
    std::deque<QueuedItem> queue_;
    bool stopping_ = false;
    bool open_ = false;
    bool busy_ = false;
    uint64_t flush_requested_ = 0;
    uint64_t flush_completed_ = 0;
    std::atomic<bool> accepting_{ false };
    std::atomic<size_t> queued_count_{ 0 };
    std::thread worker_;
    std::atomic<uint64_t> emitted_{ 0 };
    std::atomic<uint64_t> dropped_{ 0 };
    std::atomic<uint64_t> errors_{ 0 };
};

/// Fan-out sink forwarding each CirRecord to multiple child sinks.
class UWB_API MultiCirSink : public ICirSink {
public:
    void add_sink(ICirSink* sink);
    bool emit(const cir::CirRecord& rec) override;
    void flush() override;

private:
    std::vector<ICirSink*> sinks_;
};

} } // namespace runtime::rx
} // namespace openuwb
