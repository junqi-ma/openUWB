/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/rx/cir_sink.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace openuwb {
namespace runtime { namespace rx {

namespace {

inline void write_le16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void write_le32(uint8_t* p, uint32_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void write_le64(uint8_t* p, uint64_t v)
{
    for (int i = 0; i < 8; ++i)
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
}

inline void write_lef32(uint8_t* p, float v)
{
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    write_le32(p, u);
}

inline void write_lef64(uint8_t* p, double v)
{
    uint64_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    write_le64(p, u);
}

inline int16_t clamp_i16(float x)
{
    const long long r = std::llround(static_cast<double>(x));
    if (r > 32767LL)
        return 32767;
    if (r < -32768LL)
        return -32768;
    return static_cast<int16_t>(r);
}

} // namespace

bool encode_ucr5_datagram(const cir::CirRecord& rec,
                          std::vector<uint8_t>& out_buf)
{
    // Header layout: <4sIHHHHffiIddfiHHHBB (64 bytes)
    //   0..3   : "UCR5"
    //   4..7   : pulse_id (u32)
    //   8..9   : status (u16)
    //  10..11  : tap_count (u16)
    //  12..13  : rep_index (u16)
    //  14..15  : rep_count (u16)
    //  16..19  : sfd_metric (f32)
    //  20..23  : cir_peak_metric (f32)
    //  24..27  : peak_tap (i32)
    //  28..31  : estimator_us (u32)
    //  32..39  : freq_hz (f64)
    //  40..47  : freq_offset_hz (f64)
    //  48..51  : cir_scale (f32)
    //  52..55  : jam_delay_native (i32)
    //  56..57  : jam_overlap_reps (u16)
    //  58..59  : sense_preamble_reps (u16)
    //  60..61  : jam_preamble_reps (u16)
    //  62      : overlap_side (u8)
    //  63      : reserved (u8)
    constexpr size_t kUcr5HeaderBytes = 64;

    const size_t n_taps = (rec.raw_taps && rec.tap_count <= 16383)
        ? rec.tap_count
        : 0;
    float max_comp = 0.0f;
    for (size_t i = 0; i < n_taps; ++i) {
        const float re = rec.raw_taps[i].real();
        const float im = rec.raw_taps[i].imag();
        if (!std::isfinite(re) || !std::isfinite(im))
            return false;
        max_comp = std::max(max_comp, std::max(std::fabs(re), std::fabs(im)));
    }
    const float cir_scale = (max_comp > 0.0f) ? (max_comp / 32767.0f) : 1.0f;
    const float inv_scale = 1.0f / cir_scale;

    out_buf.resize(kUcr5HeaderBytes + n_taps * 4);
    uint8_t* h = out_buf.data();
    std::memset(h, 0, kUcr5HeaderBytes);

    h[0] = 'U'; h[1] = 'C'; h[2] = 'R'; h[3] = '5';
    write_le32(h + 4, static_cast<uint32_t>(rec.seq_id & 0xFFFFFFFFu));
    write_le16(h + 8, static_cast<uint16_t>(rec.status));
    write_le16(h + 10, static_cast<uint16_t>(n_taps));
    write_le16(h + 12, rec.repetition_index);
    write_le16(h + 14, rec.repetition_count);
    write_lef32(h + 16, rec.sfd_metric);
    write_lef32(h + 20, rec.peak_abs);
    write_le32(h + 24, static_cast<uint32_t>(static_cast<int32_t>(rec.peak_tap)));
    write_le32(h + 28, rec.estimator_us);
    write_lef64(h + 32, rec.center_freq_hz);
    write_lef64(h + 40, rec.freq_offset_hz);
    write_lef32(h + 48, cir_scale);
    write_le32(h + 52, static_cast<uint32_t>(rec.jam_delay_native));
    write_le16(h + 56, rec.jam_overlap_reps);
    write_le16(h + 58, rec.sense_preamble_reps);
    write_le16(h + 60, rec.jam_preamble_reps);
    h[62] = rec.overlap_side;
    h[63] = 0;

    uint8_t* payload = h + kUcr5HeaderBytes;
    for (size_t i = 0; i < n_taps; ++i) {
        const int16_t qi = clamp_i16(rec.raw_taps[i].real() * inv_scale);
        const int16_t qq = clamp_i16(rec.raw_taps[i].imag() * inv_scale);
        write_le16(payload + 4 * i, static_cast<uint16_t>(qi));
        write_le16(payload + 4 * i + 2, static_cast<uint16_t>(qq));
    }
    return true;
}

Ucr5UdpCirSink::Ucr5UdpCirSink(const std::string& host,
                               uint16_t port,
                               size_t max_queue)
    : host_(host), port_(port), max_queue_(std::max<size_t>(1, max_queue))
{
}

Ucr5UdpCirSink::~Ucr5UdpCirSink()
{
    close();
}

bool Ucr5UdpCirSink::open(std::string& error)
{
    close();
    error.clear();

    struct addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    struct addrinfo* res = nullptr;
    const std::string port_str = std::to_string(port_);
    const int gai = ::getaddrinfo(host_.c_str(), port_str.c_str(), &hints, &res);
    if (gai != 0 || !res) {
        error = std::string("getaddrinfo failed: ") + ::gai_strerror(gai);
        return false;
    }

    int fd = -1;
    for (struct addrinfo* p = res; p != nullptr; p = p->ai_next) {
        fd = ::socket(p->ai_family, p->ai_socktype | SOCK_NONBLOCK, p->ai_protocol);
        if (fd >= 0) {
            addr_storage_.assign(
                reinterpret_cast<const uint8_t*>(p->ai_addr),
                reinterpret_cast<const uint8_t*>(p->ai_addr) + p->ai_addrlen);
            addr_len_ = p->ai_addrlen;
            break;
        }
    }
    ::freeaddrinfo(res);

    if (fd < 0) {
        error = "cannot create UDP socket";
        return false;
    }

    {
        std::lock_guard<std::mutex> lk(mutex_);
        sock_fd_ = fd;
        stopping_ = false;
        open_ = true;
        queued_count_.store(0, std::memory_order_relaxed);
        accepting_.store(true, std::memory_order_release);
    }
    worker_ = std::thread(&Ucr5UdpCirSink::worker_loop, this);
    return true;
}

void Ucr5UdpCirSink::close()
{
    accepting_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!open_)
            return;
        stopping_ = true;
        cv_.notify_all();
    }
    if (worker_.joinable())
        worker_.join();
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    {
        std::lock_guard<std::mutex> lk(mutex_);
        open_ = false;
        busy_ = false;
        cv_.notify_all();
    }
    queued_count_.store(0, std::memory_order_relaxed);
}

bool Ucr5UdpCirSink::emit(const cir::CirRecord& rec)
{
    if (!accepting_.load(std::memory_order_acquire))
        return false;
    if (queued_count_.load(std::memory_order_relaxed) >= max_queue_) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    std::vector<uint8_t> dgram;
    if (!encode_ucr5_datagram(rec, dgram)) {
        errors_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!open_ || stopping_)
            return false;
        if (queue_.size() >= max_queue_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        queue_.push_back(std::move(dgram));
        queued_count_.store(queue_.size(), std::memory_order_relaxed);
    }
    cv_.notify_one();
    return true;
}

void Ucr5UdpCirSink::flush()
{
    std::unique_lock<std::mutex> lk(mutex_);
    cv_.wait(lk, [&] { return (queue_.empty() && !busy_) || !open_; });
}

CirSinkStats Ucr5UdpCirSink::stats() const
{
    CirSinkStats s;
    s.emitted = emitted_.load(std::memory_order_relaxed);
    s.dropped = dropped_.load(std::memory_order_relaxed);
    s.errors = errors_.load(std::memory_order_relaxed);
    return s;
}

void Ucr5UdpCirSink::worker_loop()
{
    for (;;) {
        std::vector<uint8_t> dgram;
        {
            std::unique_lock<std::mutex> lk(mutex_);
            cv_.wait(lk, [&] { return stopping_ || !queue_.empty(); });
            if (queue_.empty() && stopping_)
                break;
            dgram = std::move(queue_.front());
            queue_.pop_front();
            queued_count_.store(queue_.size(), std::memory_order_relaxed);
            busy_ = true;
        }

        const ssize_t sent = ::sendto(
            sock_fd_,
            dgram.data(),
            dgram.size(),
            0,
            reinterpret_cast<const struct sockaddr*>(addr_storage_.data()),
            static_cast<socklen_t>(addr_len_));
        if (sent == static_cast<ssize_t>(dgram.size())) {
            emitted_.fetch_add(1, std::memory_order_relaxed);
        } else {
            errors_.fetch_add(1, std::memory_order_relaxed);
        }

        {
            std::lock_guard<std::mutex> lk(mutex_);
            busy_ = false;
            if (queue_.empty())
                cv_.notify_all();
        }
    }
}

FileCirSink::FileCirSink(const std::string& prefix, size_t max_queue)
    : prefix_(prefix), max_queue_(std::max<size_t>(1, max_queue))
{
}

FileCirSink::~FileCirSink()
{
    close();
}

bool FileCirSink::open(std::string& error)
{
    close();
    error.clear();
    if (prefix_.empty()) {
        error = "FileCirSink prefix must not be empty";
        return false;
    }
    ucr4_.open(prefix_ + ".ucr4", std::ios::binary | std::ios::trunc);
    if (!ucr4_) {
        error = "cannot open " + prefix_ + ".ucr4";
        return false;
    }
    jsonl_.open(prefix_ + ".jsonl", std::ios::trunc);
    if (!jsonl_) {
        ucr4_.close();
        error = "cannot open " + prefix_ + ".jsonl";
        return false;
    }
    byte_offset_ = 0;
    {
        std::lock_guard<std::mutex> lk(mutex_);
        stopping_ = false;
        open_ = true;
        busy_ = false;
        flush_requested_ = 0;
        flush_completed_ = 0;
        queued_count_.store(0, std::memory_order_relaxed);
        accepting_.store(true, std::memory_order_release);
    }
    worker_ = std::thread(&FileCirSink::worker_loop, this);
    return true;
}

void FileCirSink::close()
{
    accepting_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!open_)
            return;
        stopping_ = true;
        cv_.notify_all();
    }
    if (worker_.joinable())
        worker_.join();
    if (ucr4_.is_open()) {
        ucr4_.flush();
        ucr4_.close();
    }
    if (jsonl_.is_open()) {
        jsonl_.flush();
        jsonl_.close();
    }
    {
        std::lock_guard<std::mutex> lk(mutex_);
        open_ = false;
        busy_ = false;
        cv_.notify_all();
    }
    queued_count_.store(0, std::memory_order_relaxed);
}

bool FileCirSink::emit(const cir::CirRecord& rec)
{
    if (!accepting_.load(std::memory_order_acquire))
        return false;
    if (queued_count_.load(std::memory_order_relaxed) >= max_queue_) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    QueuedItem item;
    if (!encode_ucr5_datagram(rec, item.datagram)) {
        errors_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    item.seq_id = rec.seq_id;
    item.status = static_cast<uint8_t>(rec.status);
    item.tap_count = static_cast<uint16_t>(rec.tap_count);
    item.peak_tap = rec.peak_tap;
    item.peak_abs = rec.peak_abs;
    item.freq_hz = rec.center_freq_hz;
    item.freq_offset_hz = rec.freq_offset_hz;
    item.cir_axis_origin = rec.cir_axis_origin;
    item.jam_delay_native = rec.jam_delay_native;

    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!open_ || stopping_)
            return false;
        if (queue_.size() >= max_queue_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        queue_.push_back(std::move(item));
        queued_count_.store(queue_.size(), std::memory_order_relaxed);
    }
    cv_.notify_one();
    return true;
}

void FileCirSink::flush()
{
    std::unique_lock<std::mutex> lk(mutex_);
    if (!open_)
        return;
    const uint64_t target = ++flush_requested_;
    cv_.notify_all();
    cv_.wait(lk, [&] {
        return (queue_.empty() && !busy_ && flush_completed_ >= target) ||
               !open_;
    });
}

CirSinkStats FileCirSink::stats() const
{
    CirSinkStats s;
    s.emitted = emitted_.load(std::memory_order_relaxed);
    s.dropped = dropped_.load(std::memory_order_relaxed);
    s.errors = errors_.load(std::memory_order_relaxed);
    return s;
}

void FileCirSink::worker_loop()
{
    for (;;) {
        QueuedItem item;
        bool has_item = false;
        uint64_t flush_target = 0;
        {
            std::unique_lock<std::mutex> lk(mutex_);
            cv_.wait(lk, [&] {
                return stopping_ || !queue_.empty() ||
                       flush_requested_ > flush_completed_;
            });
            if (queue_.empty() && stopping_)
                break;
            if (!queue_.empty()) {
                item = std::move(queue_.front());
                queue_.pop_front();
                queued_count_.store(queue_.size(), std::memory_order_relaxed);
                busy_ = true;
                has_item = true;
            } else {
                flush_target = flush_requested_;
                busy_ = true;
            }
        }

        if (has_item) {
            const size_t len = item.datagram.size();
            ucr4_.write(reinterpret_cast<const char*>(item.datagram.data()),
                        static_cast<std::streamsize>(len));
            if (!ucr4_) {
                errors_.fetch_add(1, std::memory_order_relaxed);
            } else {
                jsonl_ << std::fixed << std::setprecision(1)
                       << "{\"seq_id\":" << item.seq_id
                       << ",\"byte_offset\":" << byte_offset_
                       << ",\"byte_len\":" << len
                       << ",\"status\":" << static_cast<unsigned>(item.status)
                       << ",\"tap_count\":" << item.tap_count
                       << ",\"peak_tap\":" << item.peak_tap
                       << ",\"peak_abs\":" << std::setprecision(6) << item.peak_abs
                       << ",\"freq_hz\":" << std::setprecision(1) << item.freq_hz
                       << ",\"freq_offset_hz\":" << item.freq_offset_hz
                       << ",\"cir_axis_origin\":" << item.cir_axis_origin
                       << ",\"jam_delay_native\":" << item.jam_delay_native
                       << "}\n";
                if (!jsonl_) {
                    errors_.fetch_add(1, std::memory_order_relaxed);
                } else {
                    byte_offset_ += len;
                    emitted_.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }

        {
            std::lock_guard<std::mutex> lk(mutex_);
            if (queue_.empty() && flush_requested_ > flush_completed_) {
                flush_target = flush_requested_;
            }
        }
        if (flush_target > 0) {
            if (ucr4_.is_open()) {
                ucr4_.flush();
                if (!ucr4_)
                    errors_.fetch_add(1, std::memory_order_relaxed);
            }
            if (jsonl_.is_open()) {
                jsonl_.flush();
                if (!jsonl_)
                    errors_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        {
            std::lock_guard<std::mutex> lk(mutex_);
            if (flush_target > flush_completed_) {
                flush_completed_ = flush_target;
            }
            busy_ = false;
            if (queue_.empty())
                cv_.notify_all();
        }
    }
}

void MultiCirSink::add_sink(ICirSink* sink)
{
    if (sink)
        sinks_.push_back(sink);
}

bool MultiCirSink::emit(const cir::CirRecord& rec)
{
    bool all_ok = true;
    for (ICirSink* s : sinks_) {
        if (!s->emit(rec))
            all_ok = false;
    }
    return all_ok;
}

void MultiCirSink::flush()
{
    for (ICirSink* s : sinks_)
        s->flush();
}

} } // namespace runtime::rx
} // namespace openuwb
