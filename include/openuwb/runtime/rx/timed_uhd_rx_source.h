// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/radio/timed_burst_rx_backend.h>
#include <openuwb/runtime/core/timed_rx_plan.h>

namespace openuwb::runtime::rx {
class TimedUhdRxStreamSource final : public radio::IRxStreamSource {
    using Sample = std::complex<int16_t>;
    std::unique_ptr<radio::ITimedBurstRxBackend> backend_;
    TimedRxPlanCore plan_;
    std::vector<Sample> scratch_;
    TimedRxAssembled current_;
    std::deque<TimedRxWindowSpec> issued_;
    size_t offset_ = 0, acquire_count_ = 0;
    int64_t epoch_ = -1, end_ = 0;
    bool locked_ = false, closed_ = true;
    uint64_t late_commands_ = 0;
    std::vector<Sample> acquisition_;
    int64_t acquisition_start_ = 0;
    size_t acquisition_offset_ = 0;
    size_t read_acquisition(Sample*, size_t, radio::StreamReadMeta&);
    unsigned failures_ = 0;
    int64_t failed_start_ = 0;
    size_t failed_samples_ = 0;
    uint64_t discarded_tail_samples_ = 0;
    uint64_t invalid_chunks_ = 0, early_eobs_ = 0;
    std::string fatal_;
    int64_t now() const;
    bool issue(TimedRxRequest);
    bool acquire();
    size_t read(Sample*, size_t, radio::StreamReadMeta&);
public:
    TimedUhdRxStreamSource(std::unique_ptr<radio::ITimedBurstRxBackend>,
                           TimedRxPlanConfig, double acquire_ms);
    bool open() override;
    void close() override;
    bool start_stream() override;
    bool is_eof() const override { return closed_; }
    double actual_rx_rate() const override { return plan_.config().sample_rate; }
    bool fatal_error(std::string* out) const override;
    size_t read_samples(Sample*, size_t, radio::StreamReadMeta&) override;
    bool timed_locked() const { return locked_; }
    void enter_timed_locked();
    void enter_acquire();
    int64_t earliest_abs() const;
    bool queue_window(int64_t start, size_t count, uint64_t generation);
    uint64_t invalid_chunks() const { return invalid_chunks_; }
    uint64_t early_eobs() const { return early_eobs_; }
    uint64_t discarded_tail_samples() const { return discarded_tail_samples_; }
    bool needs_reacquire() const { return failures_ >= 3; }
    uint64_t late_commands() const { return late_commands_; }
    TimedRxPlanStats plan_stats() const { return plan_.stats(); }
};
}
