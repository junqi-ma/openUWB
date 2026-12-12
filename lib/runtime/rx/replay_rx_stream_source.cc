// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * File-backed SC16 replay source for the scheduled RX engine.
 *
 * Split out of scheduled_rx_engine.cc so light-weight consumers (continuous RX,
 * fixed-tone replay tools, install-consumer QA) can use the replay source
 * without pulling in the full scheduler / pipeline header.
 */

#include <openuwb/runtime/rx/replay_rx_stream_source.h>

#include <cerrno>
#include <system_error>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <fcntl.h>
#include <string>
#include <thread>
#include <unistd.h>

namespace openuwb {
namespace runtime { namespace rx {

ReplayRxStreamSource::ReplayRxStreamSource(const std::string& filepath,
                                           double sample_rate,
                                           bool paced)
    : filepath_(filepath),
      sample_rate_(sample_rate > 0.0 ? sample_rate : 998400000.0),
      paced_(paced),
      eof_(false),
      current_sample_abs_(0),
      fd_(-1)
{
}

ReplayRxStreamSource::~ReplayRxStreamSource()
{
    close();
}

bool ReplayRxStreamSource::open()
{
    close();
    error_.clear();
    fd_ = ::open(filepath_.c_str(), O_RDONLY);
    if (fd_ < 0) {
        return false;
    }
    eof_ = false;
    current_sample_abs_ = 0;
    start_time_ = std::chrono::steady_clock::now();
    return true;
}

bool ReplayRxStreamSource::fatal_error(std::string* msg) const
{
    if (msg)
        *msg = error_;
    return !error_.empty();
}

bool ReplayRxStreamSource::start_stream()
{
    // Paced replay is relative to the instant streaming starts, never to
    // open(): the pipeline opens the source before its worker-ready barrier,
    // so reusing open()'s timestamp would release a multi-millisecond burst at
    // full speed.  Unpaced replay is unaffected.
    start_time_ = std::chrono::steady_clock::now();
    return true;
}

void ReplayRxStreamSource::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    eof_ = true;
}

size_t ReplayRxStreamSource::read_samples(std::complex<int16_t>* dest,
                                          size_t max_samples,
                                          openuwb::radio::StreamReadMeta& meta)
{
    meta = openuwb::radio::StreamReadMeta{};
    if (fd_ < 0 || eof_ || max_samples == 0 || !dest) {
        eof_ = true;
        meta.is_eof = true;
        return 0;
    }

    size_t bytes_to_read = max_samples * sizeof(std::complex<int16_t>);
    char* ptr = reinterpret_cast<char*>(dest);
    size_t total_bytes_read = 0;

    while (total_bytes_read < bytes_to_read) {
        ssize_t n = ::read(fd_, ptr + total_bytes_read, bytes_to_read - total_bytes_read);
        if (n > 0) {
            total_bytes_read += static_cast<size_t>(n);
        } else if (n == 0) {
            eof_ = true;
            break;
        } else {
            if (errno == EINTR) {
                continue;
            }
            meta.error_code = errno;
            break;
        }
    }

    if (meta.error_code || total_bytes_read % sizeof(*dest) != 0) {
        error_ = "SC16 replay " + filepath_ + ": ";
        if (meta.error_code)
            error_ += std::generic_category().message(meta.error_code);
        else {
            error_ += "incomplete final sample";
            meta.error_code = EINVAL;
        }
        meta.is_eof = eof_ = true;
        return 0;
    }

    size_t samples_read = total_bytes_read / sizeof(std::complex<int16_t>);
    meta.start_sample_abs = current_sample_abs_;
    meta.has_time_spec = true;
    meta.time_spec_s = static_cast<double>(current_sample_abs_) / sample_rate_;
    meta.is_gap = false;
    meta.gap_samples = 0;
    meta.is_eof = eof_;

    if (paced_ && samples_read > 0 && sample_rate_ > 0.0) {
        int64_t target_sample = current_sample_abs_ + samples_read;
        double elapsed_s = static_cast<double>(target_sample) / sample_rate_;
        auto target_tp = start_time_ + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(elapsed_s));
        auto now = std::chrono::steady_clock::now();
        if (target_tp > now) {
            std::this_thread::sleep_until(target_tp);
        }
    }

    current_sample_abs_ += samples_read;
    return samples_read;
}

} // namespace rx
} // namespace runtime
} // namespace openuwb
