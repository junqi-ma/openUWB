// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>
#include <string>
#include <vector>
namespace openuwb::runtime::rx {
struct RxTraceRecord {
    uint64_t seq{}, t_recv_enter_ns{}, t_recv_exit_ns{}, t_protect_ns{},
             t_copy_done_ns{}, t_scan_done_ns{};
    int64_t start_sample_abs{}, gap_samples{}, ring_margin{};
    uint64_t post_wait_ns{};
    uint32_t samples{};
    int32_t error_code{};
    uint16_t backlog{};
    uint8_t flags{}, lock_state{};
};
static_assert(sizeof(RxTraceRecord) <= 96);
class RxTrace {
    std::vector<RxTraceRecord> data_;
    uint64_t next_ = 0;
public:
    explicit RxTrace(size_t capacity);
    void push(RxTraceRecord r) {
        if (data_.empty()) return;
        r.seq = next_;
        data_[next_++ & (data_.size()-1)] = r;
    }
    void dump(const std::string& path) const;
};
}
