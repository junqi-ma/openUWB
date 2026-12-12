// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/runtime/rx/rx_trace.h>
#include <fstream>
namespace openuwb::runtime::rx {
RxTrace::RxTrace(size_t capacity) {
    if (capacity & (capacity-1)) throw std::invalid_argument("trace capacity must be power of two");
    data_.resize(capacity);
}
void RxTrace::dump(const std::string& path) const {
    if (data_.empty()) return;
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(path);
    out << "seq,t_recv_enter_ns,t_recv_exit_ns,t_protect_ns,t_copy_done_ns,t_scan_done_ns,start_sample_abs,gap_samples,ring_margin,post_wait_ns,samples,error_code,backlog,flags,lock_state\n";
    for (auto i = next_ > data_.size() ? next_-data_.size() : 0; i < next_; ++i) {
        const auto& r = data_[i & (data_.size()-1)];
        out << +r.seq << ','
            << +r.t_recv_enter_ns << ','
            << +r.t_recv_exit_ns << ','
            << +r.t_protect_ns << ','
            << +r.t_copy_done_ns << ','
            << +r.t_scan_done_ns << ','
            << +r.start_sample_abs << ','
            << +r.gap_samples << ','
            << +r.ring_margin << ','
            << +r.post_wait_ns << ','
            << +r.samples << ','
            << +r.error_code << ','
            << +r.backlog << ','
            << +r.flags << ','
            << +r.lock_state << '\n';
    }
    out.close();
}
}
