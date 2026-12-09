/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX frame sources: pull-model frame descriptors for the real-time TX
 * pipeline.  See include/openuwb/runtime/tx/tx_frame_source.h for the frozen
 * contract.
 *
 * Implementation notes
 * --------------------
 *   - Every source reserves/reuses the caller's openuwb::runtime::tx::TxFrameScheduleSpec::synth.psdu storage.
 *     After the first next_frame() the steady-state path only resizes within
 *     the already reserved capacity.
 *   - File / stdin / UDP / queue input is sliced into fixed-size frames.
 *     A partial frame at EOF is emitted once (padded or short); a temporary
 *     underrun follows the configured TxUnderrunPolicy.
 *   - ScheduleFrameSource keeps all const char* SFD spellings in an owning
 *     pool so the pointer copied into ModConfig stays valid across calls.
 *   - JSONL is parsed with a tiny self-contained scanner (no third-party
 *     dependency).  Files/sockets/JSON are explicitly on the slow path and
 *     may allocate.
 */

#include <openuwb/runtime/tx/tx_frame_source.h>
#include <openuwb/support/condition_variable.h>

#include <openuwb/radio/uhd_config.h>

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "frame_source_internal.h"

namespace openuwb {
namespace runtime { namespace tx {

using namespace detail;

namespace detail {

int open_udp_socket(const std::string& bind_ip,
                    uint16_t port,
                    size_t rcvbuf_hint,
                    std::string& error)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        error = "failed to create UDP socket: ";
        error += std::strerror(errno);
        return -1;
    }

    int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    if (rcvbuf_hint > 0) {
        const size_t want = std::max<size_t>(65536, std::min<size_t>(
            rcvbuf_hint, 8u * 1024u * 1024u));
        int sz = static_cast<int>(want);
        (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &sz, sizeof(sz));
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    const std::string ip = bind_ip.empty() ? "0.0.0.0" : bind_ip;
    if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
        error = "invalid UDP bind address: " + ip;
        ::close(fd);
        return -1;
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = "failed to bind UDP socket " + ip + ":" +
                std::to_string(port) + ": " + std::strerror(errno);
        ::close(fd);
        return -1;
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) {
        error = "failed to make UDP socket non-blocking";
        ::close(fd);
        return -1;
    }
    return fd;
}

} // namespace detail

namespace {

bool wait_readable(int fd, const std::atomic<bool>& stop)
{
    // Short timeout so request_stop() wakes a Block underrun without needing
    // a self-pipe (and so a closed fd cannot spin forever).
    for (;;) {
        if (stop.load(std::memory_order_acquire))
            return false;
        pollfd p{};
        p.fd = fd;
        p.events = POLLIN;
        const int r = ::poll(&p, 1, 50);
        if (r > 0)
            return true;
        if (r < 0 && errno != EINTR)
            return true; // let the following read() report the error
        if (r == 0)
            continue;
    }
}


} // namespace

// StreamDataFrameSource
// ---------------------------------------------------------------------------

struct StreamDataFrameSource::Impl {
    explicit Impl(const StreamFrameSourceConfig& c)
        : cfg(c)
    {
        std::string ignored;
        if (validate_stream_cfg(cfg, ignored)) {
            cap = stream_payload_capacity(cfg);
            hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                              true,
                                              kUpperBoundNativeRateHz);
        }
    }

    ~Impl() { close(); }

    enum class ChunkState { Data, Eof, Again, Stopped, Error };
    enum class CollectState {
        Full,
        ShortEof,
        EmptyEof,
        Underrun,
        Stopped,
        Error
    };

    StreamFrameSourceConfig cfg;
    size_t hint = 0;
    size_t cap = 0;

    int fd = -1;
    bool own_fd = false;
    bool stdin_nonblock = false;
    int stdin_saved_flags = -1;

    bool prepared = false;
    bool eof = false;

    std::atomic<bool> stop{false};
    std::vector<uint8_t> stage;
    size_t stage_len = 0;

    // UDP leftover after a datagram larger than the current frame.
    std::vector<uint8_t> pending;
    size_t pending_off = 0;
    std::vector<uint8_t> udp_scratch;

    void close()
    {
        if (fd >= 0) {
            if (own_fd)
                ::close(fd);
            fd = -1;
        }
        own_fd = false;
        if (stdin_nonblock) {
            if (stdin_saved_flags >= 0)
                (void)::fcntl(STDIN_FILENO, F_SETFL, stdin_saved_flags);
            stdin_nonblock = false;
            stdin_saved_flags = -1;
        }
        clear_pending();
    }

    void clear_pending()
    {
        pending.clear();
        pending_off = 0;
    }

    void set_stdin_nonblock(std::string& error)
    {
        const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
        if (flags < 0) {
            error = "failed to read stdin flags: ";
            error += std::strerror(errno);
            return;
        }
        if (!stdin_nonblock) {
            stdin_saved_flags = flags;
            stdin_nonblock = true;
        }
        if (::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != 0) {
            error = "failed to set stdin non-blocking: ";
            error += std::strerror(errno);
        }
    }

    // Fill the staging buffer up to cap() bytes.  Block waits; the other
    // policies return Underrun while leaving already-staged bytes intact so a
    // SkipSlot / Idle frame does not lose stream data.
    CollectState collect(std::string& error)
    {
        while (stage_len < cap) {
            if (stop.load(std::memory_order_acquire))
                return CollectState::Stopped;

            size_t got = 0;
            const ChunkState st =
                read_chunk(stage.data() + stage_len, cap - stage_len, got,
                           error);
            switch (st) {
            case ChunkState::Data:
                stage_len += got;
                continue;
            case ChunkState::Eof:
                eof = true;
                return stage_len > 0 ? CollectState::ShortEof
                                     : CollectState::EmptyEof;
            case ChunkState::Stopped:
                return CollectState::Stopped;
            case ChunkState::Error:
                return CollectState::Error;
            case ChunkState::Again:
                if (cfg.underrun != TxUnderrunPolicy::Block)
                    return CollectState::Underrun;
                if (!wait_readable(fd, stop)) {
                    if (stop.load(std::memory_order_acquire))
                        return CollectState::Stopped;
                }
                continue;
            }
        }
        return CollectState::Full;
    }

    ChunkState read_chunk(uint8_t* dst, size_t need, size_t& got,
                          std::string& error)
    {
        got = 0;
        if (cfg.input == TxStreamInput::Udp)
            return read_udp(dst, need, got, error);
        return read_fd(dst, need, got, error);
    }

    ChunkState read_fd(uint8_t* dst, size_t need, size_t& got,
                       std::string& error)
    {
        ssize_t r;
        do {
            r = ::read(fd, dst, need);
        } while (r < 0 && errno == EINTR);
        if (r > 0) {
            got = static_cast<size_t>(r);
            return ChunkState::Data;
        }
        if (r == 0)
            return ChunkState::Eof;
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return ChunkState::Again;
        error = "stream read failed: ";
        error += std::strerror(errno);
        return ChunkState::Error;
    }

    ChunkState read_udp(uint8_t* dst, size_t need, size_t& got,
                        std::string& error)
    {
        if (pending_off < pending.size()) {
            const size_t take = std::min(need, pending.size() - pending_off);
            std::memcpy(dst, pending.data() + pending_off, take);
            pending_off += take;
            if (pending_off == pending.size()) {
                pending.clear();
                pending_off = 0;
            }
            got = take;
            return ChunkState::Data;
        }

        ssize_t r;
        do {
            r = ::recvfrom(fd, udp_scratch.data(), udp_scratch.size(), 0,
                           nullptr, nullptr);
        } while (r < 0 && errno == EINTR);
        if (r < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                return ChunkState::Again;
            error = "UDP receive failed: ";
            error += std::strerror(errno);
            return ChunkState::Error;
        }
        if (r == 0)
            return ChunkState::Again; // zero-length datagram: keep waiting

        pending.assign(udp_scratch.begin(), udp_scratch.begin() + r);
        pending_off = 0;
        const size_t take = std::min(need, pending.size());
        std::memcpy(dst, pending.data(), take);
        pending_off = take;
        if (pending_off == pending.size()) {
            pending.clear();
            pending_off = 0;
        }
        got = take;
        return ChunkState::Data;
    }

    TxFrameStatus end_of_input_policy(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out)
    {
        switch (cfg.underrun) {
        case TxUnderrunPolicy::Block:
        case TxUnderrunPolicy::Stop:
            return TxFrameStatus::EndOfStream;
        case TxUnderrunPolicy::Skip:
            return TxFrameStatus::SkipSlot;
        case TxUnderrunPolicy::Idle:
            emit_idle_frame(cfg, seq, out);
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::EndOfStream;
    }

    bool prepare(std::string& error)
    {
        close();
        error.clear();
        stop.store(false, std::memory_order_release);
        prepared = false;
        eof = false;
        stage_len = 0;

        if (!validate_stream_cfg(cfg, error))
            return false;
        cap = stream_payload_capacity(cfg);
        hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                          true,
                                          kUpperBoundNativeRateHz);
        if (hint == 0) {
            error = "invalid stream frame configuration";
            return false;
        }

        stage.assign(cap, 0);
        stage_len = 0;
        pending.clear();
        pending_off = 0;

        switch (cfg.input) {
        case TxStreamInput::File:
            if (cfg.path.empty()) {
                error = "data file path is empty";
                return false;
            }
            fd = ::open(cfg.path.c_str(), O_RDONLY);
            if (fd < 0) {
                error = "cannot open data file " + cfg.path + ": " +
                        std::strerror(errno);
                return false;
            }
            own_fd = true;
            break;
        case TxStreamInput::Stdin:
            fd = STDIN_FILENO;
            own_fd = false;
            set_stdin_nonblock(error);
            if (!error.empty())
                return false;
            break;
        case TxStreamInput::Udp:
            if (cfg.udp_port == 0) {
                error = "udp_port must be non-zero";
                return false;
            }
            fd = open_udp_socket(cfg.udp_bind, cfg.udp_port,
                                 cfg.queue_depth * 1024, error);
            if (fd < 0)
                return false;
            own_fd = true;
            udp_scratch.assign(kUdpScratchBytes, 0);
            pending.reserve(kUdpScratchBytes);
            break;
        case TxStreamInput::PushQueue:
            error = "StreamDataFrameSource does not own a push queue; "
                    "use PushQueueFrameSource";
            return false;
        }

        prepared = true;
        return true;
    }

    TxFrameStatus next_frame(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared) {
            error = "StreamDataFrameSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        // Reserve the caller's PSDU storage once; subsequent calls only
        // resize within it.
        if (out.synth.psdu.capacity() < cfg.psdu_bytes)
            out.synth.psdu.reserve(cfg.psdu_bytes);

        if (eof && stage_len == 0)
            return end_of_input_policy(seq, out);

        const CollectState st = collect(error);
        switch (st) {
        case CollectState::Error:
            return TxFrameStatus::Error;
        case CollectState::Stopped:
            return TxFrameStatus::EndOfStream;
        case CollectState::Underrun:
            // Stage bytes (if any) survive for the next slot.
            return end_of_input_policy(seq, out);
        case CollectState::EmptyEof:
            return end_of_input_policy(seq, out);
        case CollectState::ShortEof: {
            const size_t n = stage_len;
            emit_sliced_frame(cfg, seq, stage.data(), n,
                              cfg.pad_short_tail, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        case CollectState::Full:
            emit_sliced_frame(cfg, seq, stage.data(), cap, false, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::Error;
    }
};

StreamDataFrameSource::StreamDataFrameSource(const StreamFrameSourceConfig& cfg)
    : impl_(new Impl(cfg))
{
}

StreamDataFrameSource::~StreamDataFrameSource() = default;

size_t StreamDataFrameSource::max_native_samples_hint() const
{
    return impl_->hint;
}

bool StreamDataFrameSource::prepare(std::string& error)
{
    return impl_->prepare(error);
}

TxFrameStatus StreamDataFrameSource::next_frame(uint64_t seq,
                                                openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                                std::string& error)
{
    return impl_->next_frame(seq, out, error);
}

void StreamDataFrameSource::request_stop()
{
    impl_->stop.store(true, std::memory_order_release);
}

bool StreamDataFrameSource::stop_requested() const
{
    return impl_->stop.load(std::memory_order_acquire);
}

// ---------------------------------------------------------------------------
// PushQueueFrameSource
// ---------------------------------------------------------------------------

struct PushQueueFrameSource::Impl {
    explicit Impl(const StreamFrameSourceConfig& c)
        : cfg(c)
    {
        std::string ignored;
        if (validate_stream_cfg(cfg, ignored)) {
            cap = stream_payload_capacity(cfg);
            hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                              true,
                                              kUpperBoundNativeRateHz);
        }
    }

    enum class CollectState {
        Full,
        ShortEof,
        EmptyEof,
        Underrun,
        Stopped
    };

    StreamFrameSourceConfig cfg;
    size_t hint = 0;
    size_t cap = 0;
    std::atomic<bool> prepared{ false };

    std::mutex mu;
    support::ConditionVariable cv;
    std::deque<uint8_t> queue;
    // One entry per successful push_bytes() call.  queue_depth counts those
    // chunks (see the header comment in this file), not raw bytes: the
    // default 64 is a sane backlog of producer writes, whereas 64 bytes would
    // not even hold one 125-byte PSDU.
    std::deque<size_t> chunk_sizes;
    bool closed = false;

    std::atomic<bool> stop{false};
    std::vector<uint8_t> stage;
    size_t stage_len = 0;

    size_t depth() const
    {
        return cfg.queue_depth ? cfg.queue_depth : 1;
    }

    bool prepare(std::string& error)
    {
        error.clear();
        stop.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lk(mu);
            queue.clear();
            chunk_sizes.clear();
            closed = false;
        }
        cv.notify_all();
        prepared.store(false, std::memory_order_release);
        stage_len = 0;

        if (!validate_stream_cfg(cfg, error))
            return false;
        if (cfg.queue_depth == 0) {
            error = "queue_depth must be >= 1";
            return false;
        }
        cap = stream_payload_capacity(cfg);
        hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                          true,
                                          kUpperBoundNativeRateHz);
        if (hint == 0) {
            error = "invalid push-queue frame configuration";
            return false;
        }
        stage.assign(cap, 0);
        stage_len = 0;
        prepared.store(true, std::memory_order_release);
        return true;
    }

    bool push_bytes(const uint8_t* data, size_t len, std::string& error)
    {
        error.clear();
        if (!prepared.load(std::memory_order_acquire)) {
            error = "PushQueueFrameSource::push_bytes before prepare()";
            return false;
        }
        if (len == 0)
            return true;
        if (!data) {
            error = "push_bytes: null data";
            return false;
        }

        std::unique_lock<std::mutex> lk(mu);
        if (cfg.underrun == TxUnderrunPolicy::Block) {
            cv.wait(lk, [&] {
                return stop.load(std::memory_order_acquire) || closed ||
                       chunk_sizes.size() < depth();
            });
        }
        if (stop.load(std::memory_order_acquire)) {
            error = "push_bytes: source stopped";
            return false;
        }
        if (closed) {
            error = "push_bytes: input closed";
            return false;
        }
        if (chunk_sizes.size() >= depth())
            return false; // full; caller retries (non-Block contract)

        queue.insert(queue.end(), data, data + len);
        chunk_sizes.push_back(len);
        cv.notify_all();
        return true;
    }

    void close_input()
    {
        {
            std::lock_guard<std::mutex> lk(mu);
            closed = true;
        }
        cv.notify_all();
    }

    CollectState collect(std::string& error)
    {
        (void)error;
        if (stage_len >= cap)
            return CollectState::Full;

        std::unique_lock<std::mutex> lk(mu);
        while (stage_len < cap) {
            if (stop.load(std::memory_order_acquire))
                return CollectState::Stopped;

            if (!queue.empty()) {
                size_t front = chunk_sizes.empty() ? queue.size()
                                                   : chunk_sizes.front();
                const size_t take = std::min(
                    {cap - stage_len, front, queue.size()});
                for (size_t k = 0; k < take; ++k) {
                    stage[stage_len++] = queue.front();
                    queue.pop_front();
                }
                if (!chunk_sizes.empty()) {
                    chunk_sizes.front() -= take;
                    if (chunk_sizes.front() == 0)
                        chunk_sizes.pop_front();
                }
                cv.notify_all();
                continue;
            }

            if (closed)
                return stage_len > 0 ? CollectState::ShortEof
                                     : CollectState::EmptyEof;

            switch (cfg.underrun) {
            case TxUnderrunPolicy::Block:
                cv.wait_for(lk, std::chrono::milliseconds(50));
                continue;
            case TxUnderrunPolicy::Skip:
            case TxUnderrunPolicy::Idle:
            case TxUnderrunPolicy::Stop:
                return CollectState::Underrun;
            }
        }
        return CollectState::Full;
    }

    TxFrameStatus end_of_input_policy(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out)
    {
        switch (cfg.underrun) {
        case TxUnderrunPolicy::Block:
        case TxUnderrunPolicy::Stop:
            return TxFrameStatus::EndOfStream;
        case TxUnderrunPolicy::Skip:
            return TxFrameStatus::SkipSlot;
        case TxUnderrunPolicy::Idle:
            emit_idle_frame(cfg, seq, out);
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::EndOfStream;
    }

    TxFrameStatus next_frame(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared.load(std::memory_order_acquire)) {
            error = "PushQueueFrameSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        if (out.synth.psdu.capacity() < cfg.psdu_bytes)
            out.synth.psdu.reserve(cfg.psdu_bytes);

        const CollectState st = collect(error);
        switch (st) {
        case CollectState::Stopped:
            return TxFrameStatus::EndOfStream;
        case CollectState::Underrun:
            return end_of_input_policy(seq, out);
        case CollectState::EmptyEof:
            return end_of_input_policy(seq, out);
        case CollectState::ShortEof: {
            const size_t n = stage_len;
            emit_sliced_frame(cfg, seq, stage.data(), n,
                              cfg.pad_short_tail, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        case CollectState::Full:
            emit_sliced_frame(cfg, seq, stage.data(), cap, false, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::Error;
    }
};

PushQueueFrameSource::PushQueueFrameSource(const StreamFrameSourceConfig& cfg)
    : impl_(new Impl(cfg))
{
}

PushQueueFrameSource::~PushQueueFrameSource()
{
    impl_->stop.store(true, std::memory_order_release);
    impl_->cv.notify_all();
}

bool PushQueueFrameSource::prepare(std::string& error)
{
    return impl_->prepare(error);
}

size_t PushQueueFrameSource::max_native_samples_hint() const
{
    return impl_->hint;
}

TxFrameStatus PushQueueFrameSource::next_frame(uint64_t seq,
                                               openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                               std::string& error)
{
    return impl_->next_frame(seq, out, error);
}

void PushQueueFrameSource::request_stop()
{
    impl_->stop.store(true, std::memory_order_release);
    impl_->cv.notify_all();
}

bool PushQueueFrameSource::stop_requested() const
{
    return impl_->stop.load(std::memory_order_acquire);
}

bool PushQueueFrameSource::push_bytes(const uint8_t* data, size_t len,
                                      std::string& error)
{
    return impl_->push_bytes(data, len, error);
}

void PushQueueFrameSource::close_input()
{
    impl_->close_input();
}

// ---------------------------------------------------------------------------

} // namespace tx
} // namespace runtime
} // namespace openuwb
