// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/runtime/rx/timed_uhd_rx_source.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openuwb::runtime::rx {
TimedUhdRxStreamSource::TimedUhdRxStreamSource(
    std::unique_ptr<radio::ITimedBurstRxBackend> backend, TimedRxPlanConfig cfg, double ms)
    : backend_(std::move(backend)), plan_(cfg), scratch_(65536)
{
    if (!TimedRxPlanCore::validate_config(cfg) || cfg.max_lookahead > 16 ||
        cfg.sample_rate > 1250e6 || cfg.command_lead_s > 0.1 ||
        cfg.alignment > 1024 || !(ms > 0 && ms <= 50) || cfg.max_samples_per_command)
        throw std::invalid_argument("invalid timed UHD configuration");
    acquire_count_ = std::ceil(ms*cfg.sample_rate/1000);
}

bool TimedUhdRxStreamSource::open()
{
    if (!backend_ || !backend_->open()) return false;
    const auto spc = backend_->capabilities().rx_samples_per_cycle;
    if (!spc || plan_.config().alignment % spc || backend_->actual_rx_rate()!=actual_rx_rate()) {
        backend_->close();
        return false;
    }
    // Touch the full acquisition buffer before choosing the command time.
    const size_t a = plan_.config().alignment;
    acquisition_.resize((acquire_count_+a-1)/a*a);
    acquisition_offset_ = acquisition_.size();
    invalid_chunks_ = early_eobs_ = late_commands_ = 0;
    closed_ = false;
    locked_ = false;
    epoch_ = -1;
    end_ = failures_ = 0;
    failed_samples_ = discarded_tail_samples_ = 0;
    fatal_.clear();
    plan_.reset();
    issued_.clear();
    current_ = {};
    offset_ = 0;
    return true;
}

void TimedUhdRxStreamSource::close()
{
    if (!closed_) backend_->close();
    closed_ = true;
}

int64_t TimedUhdRxStreamSource::now() const
{
    int64_t ticks;
    if (!backend_->get_device_time_ticks(ticks) || ticks < 0 || ticks > INT64_MAX/2)
        throw std::runtime_error("invalid UHD device time");
    return ticks;
}

int64_t TimedUhdRxStreamSource::earliest_abs() const
{
    return now()-epoch_ + int64_t(std::ceil(plan_.config().command_lead_s*actual_rx_rate()))
           + 2*int64_t(plan_.config().alignment);
}

bool TimedUhdRxStreamSource::issue(TimedRxRequest req)
{
    // Plan in hardware ticks. Subtract the first successful start only on delivery.
    if (!plan_.queue_request(req)) throw std::runtime_error("timed queue full");
    TimedRxWindowSpec spec;
    if (!plan_.next_command(now()/actual_rx_rate(),spec)) {
        TimedRxAssembled cancelled;
        plan_.take_assembled(cancelled);
        return false;
    }
    if (!backend_->issue_timed_burst(spec.device_start,spec.device_samples))
        throw std::runtime_error("failed to issue timed RX command");
    issued_.push_back(spec);
    return true;
}

bool TimedUhdRxStreamSource::acquire()
{
    const double delay = epoch_ < 0 ? 0.002 : 0.020;
    const int64_t a = plan_.config().alignment;
    const int64_t earliest = now()+int64_t(std::ceil(
        (delay+plan_.config().command_lead_s)*actual_rx_rate()));
    acquisition_start_ = (earliest+a-1)/a*a;
    acquisition_offset_ = 0;
    return backend_->issue_timed_burst(acquisition_start_, acquisition_.size());
}

bool TimedUhdRxStreamSource::start_stream() { return !closed_ && acquire(); }

void TimedUhdRxStreamSource::enter_timed_locked()
{
    if (epoch_ < 0 || !backend_->stop_and_flush())
        throw std::runtime_error("cannot transition to timed RX");
    current_ = {};
    offset_ = 0;
    failed_samples_ = 0;
    locked_ = true;
    failures_ = 0;
}

void TimedUhdRxStreamSource::enter_acquire()
{
    if (!backend_->stop_and_flush()) throw std::runtime_error("timed drain failed");
    issued_.clear();
    plan_.reset();
    current_ = {};
    offset_ = 0;
    failures_ = 0;
    locked_ = false;
    acquisition_offset_ = acquisition_.size();
}

bool TimedUhdRxStreamSource::queue_window(int64_t start, size_t count, uint64_t generation)
{
    if (!locked_ || start < 0 || start > INT64_MAX/4 || !count || count > (1u<<22) ||
        issued_.size() >= plan_.config().max_lookahead) return false;
    return issue({epoch_+start,count,generation});
}

bool TimedUhdRxStreamSource::fatal_error(std::string* out) const
{
    if (out) *out = fatal_;
    return !fatal_.empty();
}

size_t TimedUhdRxStreamSource::read_samples(Sample* dst,size_t max,radio::StreamReadMeta& m)
{
    m = {};
    try { return read(dst,max,m); }
    catch (const std::exception& ex) { fatal_ = ex.what(); m.is_eof = true; return 0; }
}

size_t TimedUhdRxStreamSource::read_acquisition(Sample* dst,size_t max,radio::StreamReadMeta& m)
{
    if (acquisition_offset_ == acquisition_.size() && !acquire())
        throw std::runtime_error("cannot issue acquisition burst");
    if (!acquisition_offset_) {
        size_t filled = 0;
        while (filled < acquisition_.size()) {
            radio::TimedBurstChunkMeta md;
            const auto room = acquisition_.size()-filled;
            const auto n = backend_->recv_chunk(acquisition_.data()+filled,
                                                std::min(room,scratch_.size()),0.25,md);
            if (!n || n > room || md.error_code || md.late_command || md.overflow ||
                md.timeout || md.out_of_sequence || !md.has_time_spec ||
                md.start_ticks != acquisition_start_+int64_t(filled) ||
                (md.end_of_burst && n != room)) {
                late_commands_ += md.late_command;
                m.error_code = md.error_code;
                m.overflow = md.overflow;
                m.timeout = md.timeout;
                m.out_of_sequence = md.out_of_sequence;
                m.start_sample_abs = end_;
                m.is_gap = true;
                if (!backend_->stop_and_flush()) throw std::runtime_error("acquisition drain failed");
                acquisition_offset_ = acquisition_.size();
                return 0;
            }
            filled += n;
        }
        if (epoch_ < 0) epoch_ = acquisition_start_;
    }
    const size_t n = std::min(max,acquisition_.size()-acquisition_offset_);
    m.has_time_spec = true;
    m.time_ticks = acquisition_start_ + acquisition_offset_;
    m.time_spec_s = m.time_ticks/actual_rx_rate();
    m.start_sample_abs = m.time_ticks-epoch_;
    m.gap_samples = m.start_sample_abs-end_;
    m.is_gap = m.gap_samples != 0;
    std::copy_n(acquisition_.data()+acquisition_offset_,n,dst);
    acquisition_offset_ += n;
    end_ = m.start_sample_abs+n;
    m.end_of_burst = acquisition_offset_ == acquisition_.size();
    return n;
}

size_t TimedUhdRxStreamSource::read(Sample* dst,size_t max,radio::StreamReadMeta& m)
{
    if (!locked_) return read_acquisition(dst,max,m);
    if (offset_ == current_.samples.size()) {
        current_ = {};
        offset_ = 0;
        if (issued_.empty())
            throw std::runtime_error("no scheduled burst");
        const auto spec = issued_.front();
        int64_t expected = spec.device_start;
        // UHD can report a sequence error before delivering the remainder
        // of that burst. Only discard timestamps inside the failed command,
        // bounded by one burst even on a repeating hardware clock.
        const size_t tail_limit = failed_samples_;
        size_t tail_budget = tail_limit;
        failed_samples_ = 0;
        while (!plan_.take_assembled(current_)) {
            radio::TimedBurstChunkMeta md;
            auto n = backend_->recv_chunk(scratch_.data(),scratch_.size(),0.25,md);
            const bool bad = md.overflow || md.out_of_sequence || md.late_command || md.timeout;
            if (n > scratch_.size() || (!bad && md.error_code))
                throw std::runtime_error("invalid timed RX metadata");
            if (tail_budget && !bad && n && n <= tail_budget && md.has_time_spec &&
                md.start_ticks >= failed_start_ && md.start_ticks < spec.device_start &&
                uint64_t(md.start_ticks - failed_start_) <= tail_limit - n &&
                n <= uint64_t(spec.device_start - md.start_ticks)) {
                discarded_tail_samples_ += n;
                tail_budget = md.end_of_burst ? 0 : tail_budget - n;
                continue;
            }
            tail_budget = 0;
            if (!bad && (!n || !md.has_time_spec || md.start_ticks != expected ||
                          n > spec.device_samples-size_t(expected-spec.device_start))) {
                ++invalid_chunks_;
                plan_.flush_partial();
                continue;
            }
            TimedRxChunk chunk;
            chunk.device_start = expected;
            chunk.data = scratch_.data();
            chunk.count = n;
            chunk.overflow = md.overflow || md.out_of_sequence;
            chunk.late_command = md.late_command;
            chunk.timeout = md.timeout;
            plan_.on_chunk(chunk);
            expected += n;
            if (bad) {
                m.error_code = md.error_code;
                m.timeout = md.timeout;
                if (md.out_of_sequence && !md.end_of_burst) {
                    failed_start_ = spec.device_start;
                    failed_samples_ = spec.device_samples;
                }
                m.out_of_sequence = md.out_of_sequence;
                m.overflow = md.overflow;
            }
            if (md.end_of_burst && !plan_.assembled_ready()) {
                ++early_eobs_;
                plan_.flush_partial();
            }
        }
        issued_.pop_front();
        if (current_.terminal != TimedRxTerminal::Complete || current_.received != spec.device_samples) {
            late_commands_ += current_.terminal == TimedRxTerminal::LateCommand;
            ++failures_;
            current_ = {};
            m.start_sample_abs = end_;
            m.is_gap = true;
            return 0;
        }
        failures_ = 0;
        if (epoch_ < 0) epoch_ = spec.device_start;
    }
    const size_t n = std::min(max,current_.samples.size()-offset_);
    m.has_time_spec = true;
    m.time_ticks = current_.spec.device_start + offset_;
    m.time_spec_s = m.time_ticks/actual_rx_rate();
    m.start_sample_abs = m.time_ticks-epoch_;
    m.gap_samples = m.start_sample_abs-end_;
    m.is_gap = m.gap_samples != 0;
    std::copy_n(current_.samples.data()+offset_,n,dst);
    offset_ += n;
    end_ = m.start_sample_abs+n;
    m.end_of_burst = offset_ == current_.samples.size();
    return n;
}
}
