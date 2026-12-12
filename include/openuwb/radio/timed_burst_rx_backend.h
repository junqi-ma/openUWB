// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/radio/uhd_rx_stream_source.h>
namespace openuwb::radio {

struct TimedBurstChunkMeta {
    int64_t start_ticks = 0;      // md.time_spec.to_ticks(actual_rate)
    bool has_time_spec = false;
    bool end_of_burst = false;
    bool overflow = false;
    bool out_of_sequence = false;
    bool late_command = false;
    bool timeout = false;
    int error_code = 0;
};

class UWB_API ITimedBurstRxBackend {
public:
    virtual ~ITimedBurstRxBackend() = default;
    virtual bool open() = 0;
    virtual void close() = 0;
    virtual double actual_rx_rate() const = 0;
    virtual RadioDeviceCapabilities capabilities() const = 0;

    // 读取当前 USRP 硬件时钟（整数 ticks）
    virtual bool get_device_time_ticks(int64_t& out_ticks, std::string* err = nullptr) const = 0;

    // 连续流起停（用于 Acquire 进锁阶段，或切回 Timed 前排空残包）
    virtual bool start_continuous(std::string* err = nullptr) = 0;
    // 下发 STOP_CONTINUOUS 并以短超时（如 5 ms）循环 recv 排空硬件/DPDK 残留包直至超时
    virtual bool stop_and_flush(size_t* drained_samples = nullptr, std::string* err = nullptr) = 0;

    // 下发单次定时突发：STREAM_MODE_NUM_SAMPS_AND_DONE, stream_now = false
    // start_ticks 与 num_samples 必须已按 capabilities().rx_samples_per_cycle 对齐
    virtual bool issue_timed_burst(int64_t start_ticks, size_t num_samples,
                                   std::string* err = nullptr) = 0;

    virtual size_t recv_chunk(std::complex<int16_t>* dest, size_t max_samples,
                              double timeout_s, TimedBurstChunkMeta& meta) = 0;
};

// 工厂函数（无 UHD 构建返回 nullptr）
UWB_API std::unique_ptr<ITimedBurstRxBackend>
make_uhd_timed_burst_rx_backend(const UhdDeviceSourceConfig& cfg);

}
