/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * FakeTrxEchoBackend implementation (split out of the public header).
 */

#include <openuwb/radio/fake_trx_echo_backend.h>

#include <chrono>

namespace openuwb {
namespace radio {

FakeTrxEchoBackend::FakeTrxEchoBackend(const Config& cfg)
    : d_cfg(cfg)
{
}

bool FakeTrxEchoBackend::prepare(std::string& error)
{
    (void)error; // never fails; idempotent (restart-safe reset)
    std::lock_guard<std::mutex> lock(d_mutex);
    d_prepared = true;
    reset_locked();
    return true;
}

BurstStatus FakeTrxEchoBackend::issue_rx(const RxCommand& cmd,
                                        std::string& error)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    if (!d_prepared) {
        error = "backend not prepared";
        return BurstStatus::BackendError;
    }
    if (d_stop) {
        error = "backend stopped";
        return BurstStatus::StopDuringIo;
    }
    if (!valid_fragment_list(cmd.fragments, cmd.fragment_count)) {
        error = "invalid rx fragment list";
        return BurstStatus::BackendError;
    }
    // Clear any stale result/record for this index (restart reuse).
    d_results.erase(cmd.schedule_index);
    d_records.erase(cmd.schedule_index);
    d_active_fault = take_fault_locked(cmd.schedule_index);
    if (d_active_fault == BurstStatus::LateCommand) {
        error = "late command (injected): rx_ticks in the device past";
        return BurstStatus::LateCommand;
    }
    if (cmd.rx_ticks <= d_device_ticks) {
        error = "late command: rx_ticks <= device time";
        return BurstStatus::LateCommand;
    }
    d_rx_armed = true;
    d_armed_index = cmd.schedule_index;
    d_pending_rx.schedule_index = cmd.schedule_index;
    d_pending_rx.rx_ticks = cmd.rx_ticks;
    d_pending_rx.total_samples = cmd.total_samples;
    d_pending_rx.fragment_count = cmd.fragment_count;
    for (size_t i = 0; i < cmd.fragment_count; ++i)
        d_pending_rx.fragments[i] = cmd.fragments[i];
    return BurstStatus::Ok;
}

BurstStatus FakeTrxEchoBackend::issue_tx(const TxCommand& cmd,
                                        std::string& error)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    if (!d_prepared) {
        error = "backend not prepared";
        return BurstStatus::BackendError;
    }
    if (d_stop) {
        error = "backend stopped";
        return BurstStatus::StopDuringIo;
    }
    if (cmd.tx_channel_count > 1)
        return issue_tx_multi_locked(cmd, error);
    if (d_active_fault == BurstStatus::BrokenChain) {
        error = "broken chain (injected): fragment flags corrupted";
        return BurstStatus::BrokenChain;
    }
    if (!valid_fragment_list(cmd.fragments, cmd.fragment_count)) {
        error = "broken chain: invalid TX fragment flags";
        return BurstStatus::BrokenChain;
    }
    if (!d_rx_armed || d_armed_index != cmd.schedule_index) {
        error = "broken chain: TX issued without armed RX for the "
                "same schedule index";
        return BurstStatus::BrokenChain;
    }
    if (cmd.tx_ticks <= d_device_ticks) {
        error = "late command: tx_ticks <= device time";
        return BurstStatus::LateCommand;
    }

    FakeBurstRecord rec;
    rec.schedule_index = cmd.schedule_index;
    rec.tx_samples_requested = cmd.total_samples;
    bool first_call = true;
    uint64_t sent_total = 0;
    for (size_t i = 0; i < cmd.fragment_count; ++i) {
        const BurstFragment& f = cmd.fragments[i];
        uint64_t done = 0;
        while (done < f.count) {
            const uint64_t remaining = f.count - done;
            uint64_t chunk = remaining;
            if (d_cfg.max_io_chunk != 0 && chunk > d_cfg.max_io_chunk)
                chunk = d_cfg.max_io_chunk;
            unsigned call_flags = f.flags;
            if (!first_call)
                call_flags &= ~(kFlagTimeSpec | kFlagStartOfBurst);
            rec.tx_flags.push_back(static_cast<uint8_t>(call_flags));
            ++rec.tx_calls;
            if (chunk < remaining)
                ++rec.tx_reissues;
            if (f.tx_data != nullptr) {
                rec.tx_stitched.insert(
                    rec.tx_stitched.end(), f.tx_data + done * 2,
                    f.tx_data + (done + chunk) * 2);
            }
            done += chunk;
            sent_total += chunk;
            first_call = false;
            if (d_stop) {
                // Natural stop mid-send: partial record, worker
                // synthesizes the StopDuringIo result.
                rec.tx_samples_sent = sent_total;
                rec.status = BurstStatus::StopDuringIo;
                rec.error = "stop during TX send (in flight)";
                rec.tx_channel_count = 1;
                rec.tx_stitched_ch.assign(1, rec.tx_stitched);
                d_records[rec.schedule_index] = std::move(rec);
                return BurstStatus::StopDuringIo;
            }
        }
    }
    rec.tx_samples_sent = sent_total;
    rec.tx_channel_count = 1;
    rec.tx_stitched_ch.assign(1, rec.tx_stitched);

    BurstResult res;
    res.schedule_index = cmd.schedule_index;
    res.tx_ticks = cmd.tx_ticks;
    res.rx_ticks = d_pending_rx.rx_ticks;
    res.tx_samples_requested = cmd.total_samples;
    res.tx_samples_sent = sent_total;
    res.tx_channel_count = 1;
    res.tx_wire_samples_requested = cmd.total_samples;
    res.tx_wire_samples_sent = sent_total;
    res.rx_samples_requested = d_pending_rx.total_samples;

    if (d_active_fault == BurstStatus::Overflow ||
        d_active_fault == BurstStatus::StopDuringIo) {
        // Deliver the faulted result now; no RX samples are produced.
        res.status = d_active_fault;
        res.error = fault_error_locked(d_active_fault);
        d_records[rec.schedule_index] = std::move(rec);
        d_results.emplace(cmd.schedule_index, res);
        d_rx_armed = false;
        d_cv.notify_all();
        return BurstStatus::Ok; // completion pending at collect
    }
    if (d_active_fault == BurstStatus::Timeout) {
        // The RX stream NEVER completes: no result is queued, so the
        // worker blocks in collect_result() for the full wait and
        // then synthesizes the Timeout result (or StopDuringIo if a
        // stop was requested first).  The orphaned command counts as
        // unmatched (bounded).
        res.status = BurstStatus::Timeout;
        res.error = fault_error_locked(BurstStatus::Timeout);
        d_records[rec.schedule_index] = std::move(rec);
        d_rx_armed = false;
        if (d_unmatched_kept < kAsyncUnmatchedCap) {
            ++d_async.unmatched;
            ++d_unmatched_kept;
        } else {
            ++d_async.dropped;
        }
        d_cv.notify_all();
        return BurstStatus::Ok; // completion never arrives
    }

    // Execute the timed RX stream (the backend-internal recv loop).
    bool rx_first_call = true;
    uint64_t received_total = 0;
    for (size_t i = 0; i < d_pending_rx.fragment_count; ++i) {
        const BurstFragment& f = d_pending_rx.fragments[i];
        uint64_t done = 0;
        while (done < f.count) {
            const uint64_t remaining = f.count - done;
            uint64_t chunk = remaining;
            if (d_cfg.max_io_chunk != 0 && chunk > d_cfg.max_io_chunk)
                chunk = d_cfg.max_io_chunk;
            unsigned call_flags = f.flags;
            if (!rx_first_call)
                call_flags &= ~(kFlagTimeSpec | kFlagStartOfBurst);
            rec.rx_flags.push_back(static_cast<uint8_t>(call_flags));
            ++rec.rx_calls;
            if (chunk < remaining)
                ++rec.rx_reissues;
            if (f.rx_data != nullptr) {
                for (uint64_t e = 0; e < chunk; ++e) {
                    const uint64_t pos = f.offset + done + e;
                    f.rx_data[(done + e) * 2] =
                        expected_rx_sample(cmd.schedule_index, pos * 2);
                    f.rx_data[(done + e) * 2 + 1] =
                        expected_rx_sample(cmd.schedule_index,
                                           pos * 2 + 1);
                }
                rec.rx_stitched.insert(
                    rec.rx_stitched.end(), f.rx_data + done * 2,
                    f.rx_data + (done + chunk) * 2);
            }
            done += chunk;
            received_total += chunk;
            rx_first_call = false;
            if (d_stop) {
                rec.rx_samples_received = received_total;
                rec.status = BurstStatus::StopDuringIo;
                rec.error = "stop during RX recv (in flight)";
                d_records[rec.schedule_index] = std::move(rec);
                return BurstStatus::StopDuringIo;
            }
        }
    }
    rec.rx_samples_received = received_total;
    rec.rx_time_ticks = d_pending_rx.rx_ticks;
    rec.status = (rec.tx_reissues + rec.rx_reissues) > 0
                     ? BurstStatus::PartialHandled
                     : BurstStatus::Ok;
    res.rx_time_ticks = d_pending_rx.rx_ticks;
    res.rx_samples_received = received_total;
    res.tx_reissues = rec.tx_reissues;
    res.rx_reissues = rec.rx_reissues;
    res.status = rec.status;
    ++d_async.ack;
    d_records[rec.schedule_index] = std::move(rec);
    d_results.emplace(cmd.schedule_index, res);
    d_rx_armed = false;
    d_device_ticks += d_cfg.device_time_auto_advance;
    d_cv.notify_all();
    return BurstStatus::Ok;
}

bool FakeTrxEchoBackend::collect_result(uint64_t schedule_index,
                                       uint64_t wait_ms,
                                       BurstResult& out)
{
    std::unique_lock<std::mutex> lock(d_mutex);
    ++d_collect_waiters;
    const auto wait = std::chrono::milliseconds(wait_ms);
    d_cv.wait_for(lock, wait, [&] {
        return d_results.count(schedule_index) != 0 || d_stop;
    });
    --d_collect_waiters;
    auto it = d_results.find(schedule_index);
    if (it != d_results.end()) {
        out = it->second;
        d_results.erase(it);
        return true;
    }
    if (d_stop) {
        out = BurstResult{};
        out.schedule_index = schedule_index;
        out.status = BurstStatus::StopDuringIo;
        out.error = "backend stopped while RX I/O in flight";
        return true;
    }
    return false; // caller synthesizes Timeout
}

void FakeTrxEchoBackend::abort_rx()
{
    std::lock_guard<std::mutex> lock(d_mutex);
    d_rx_armed = false;
    ++d_abort_count;
}

void FakeTrxEchoBackend::request_stop()
{
    std::lock_guard<std::mutex> lock(d_mutex);
    d_stop = true;
    d_cv.notify_all();
}

bool FakeTrxEchoBackend::stop_requested() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_stop;
}

int64_t FakeTrxEchoBackend::device_time_ticks() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_device_ticks;
}

BurstStatus FakeTrxEchoBackend::tune(double freq_hz, std::string& error)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    (void)error;
    d_center_freq_hz = freq_hz;
    return BurstStatus::Ok;
}

BurstStatus FakeTrxEchoBackend::tune_tx_channel(size_t logical_channel,
                                               double hz,
                                               double& actual_hz,
                                               std::string& error)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    if (logical_channel >= kEchoMaxTxChannels) {
        error = "tune_tx_channel: logical channel out of range";
        return BurstStatus::BackendError;
    }
    d_tx_tune_calls.emplace_back(logical_channel, hz);
    d_tx_freqs_hz[logical_channel] = hz;
    actual_hz = hz;
    return BurstStatus::Ok;
}

TxAsyncCounts FakeTrxEchoBackend::tx_async_counts() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_async;
}

RadioDeviceCapabilities FakeTrxEchoBackend::capabilities() const
{
    RadioDeviceCapabilities caps;
    caps.model = d_cfg.device_model;
    caps.product_name = radio_device_model_name(d_cfg.device_model);
    caps.master_clock_rate_hz = d_cfg.master_clock_rate_hz;
    caps.actual_rx_rate_hz = d_cfg.sample_rate_hz;
    caps.actual_tx_rate_hz = d_cfg.sample_rate_hz;
    caps.rx_samples_per_cycle = default_rx_samples_per_cycle(d_cfg.device_model);
    return caps;
}

double FakeTrxEchoBackend::center_freq_hz() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_center_freq_hz;
}

std::vector<std::pair<size_t, double>> FakeTrxEchoBackend::tx_tune_calls() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_tx_tune_calls;
}

double FakeTrxEchoBackend::tx_channel_freq_hz(size_t logical_channel) const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    if (logical_channel >= kEchoMaxTxChannels)
        return 0.0;
    return d_tx_freqs_hz[logical_channel];
}

void FakeTrxEchoBackend::inject_tx_async_unmatched(uint64_t n)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    for (uint64_t i = 0; i < n; ++i) {
        if (d_unmatched_kept < kAsyncUnmatchedCap) {
            ++d_async.unmatched;
            ++d_unmatched_kept;
        } else {
            ++d_async.dropped;
        }
    }
}

int16_t FakeTrxEchoBackend::expected_rx_sample(uint64_t schedule_index,
                                              uint64_t element)
{
    const uint64_t v =
        schedule_index * 40503ull + element * 7919ull + 12345ull;
    return static_cast<int16_t>((v & 0x7FFF) - 0x4000);
}

void FakeTrxEchoBackend::set_device_time(int64_t ticks)
{
    std::lock_guard<std::mutex> lock(d_mutex);
    d_device_ticks = ticks;
}

uint64_t FakeTrxEchoBackend::collect_waiters() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_collect_waiters;
}

uint64_t FakeTrxEchoBackend::abort_count() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_abort_count;
}

size_t FakeTrxEchoBackend::burst_count() const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    return d_records.size();
}

bool FakeTrxEchoBackend::find_record(uint64_t schedule_index,
                                     FakeBurstRecord& out) const
{
    std::lock_guard<std::mutex> lock(d_mutex);
    auto it = d_records.find(schedule_index);
    if (it == d_records.end())
        return false;
    out = it->second;
    return true;
}

void FakeTrxEchoBackend::reset_locked()
{
    d_stop = false;
    d_rx_armed = false;
    d_armed_index = 0;
    d_active_fault = BurstStatus::Ok;
    d_device_ticks = d_cfg.device_time_start;
    d_center_freq_hz = 0.0;
    d_results.clear();
    d_records.clear();
    d_collect_waiters = 0;
    d_abort_count = 0;
    d_pending_rx = PendingRx{};
    d_tx_tune_calls.clear();
    d_tx_freqs_hz.fill(0.0);
    d_async = TxAsyncCounts{};
    d_unmatched_kept = 0;
}

BurstStatus FakeTrxEchoBackend::take_fault_locked(uint64_t schedule_index)
{
    auto it = d_cfg.faults.find(schedule_index);
    if (it == d_cfg.faults.end())
        return BurstStatus::Ok;
    const BurstStatus f = it->second;
    d_cfg.faults.erase(it);
    return f;
}

const char* FakeTrxEchoBackend::fault_error_locked(BurstStatus f) const
{
    switch (f) {
    case BurstStatus::Timeout:
        return "RX stream did not complete (injected timeout)";
    case BurstStatus::Overflow:
        return "RX overflow reported by device (injected)";
    case BurstStatus::StopDuringIo:
        return "stop while I/O in flight (injected)";
    default:
        return "injected fault";
    }
}

bool FakeTrxEchoBackend::valid_multitx_fragment_list(
    const TxBurstFragment* frags, size_t count, size_t nch)
{
    if (frags == nullptr || count == 0 ||
        count > support::kBurstMaxFragmentsPerBurst)
        return false;
    if (nch < 2 || nch > kEchoMaxTxChannels)
        return false;
    for (size_t i = 0; i < count; ++i) {
        const unsigned f = frags[i].flags;
        if (frags[i].count == 0)
            return false;
        for (size_t c = 0; c < nch; ++c)
            if (frags[i].tx_data[c] == nullptr)
                return false;
        if (i == 0) {
            if (!(f & kFlagTimeSpec) || !(f & kFlagStartOfBurst))
                return false;
        } else if (f & (kFlagTimeSpec | kFlagStartOfBurst)) {
            return false;
        }
        if (i + 1 == count) {
            if (!(f & kFlagEndOfBurst))
                return false;
        } else if (f & kFlagEndOfBurst) {
            return false;
        }
    }
    return true;
}

BurstStatus FakeTrxEchoBackend::issue_tx_multi_locked(const TxCommand& cmd,
                                                     std::string& error)
{
    const size_t nch = cmd.tx_channel_count;
    if (!valid_multitx_fragment_list(cmd.tx_multi_fragments,
                                     cmd.fragment_count, nch)) {
        error = "broken chain: invalid multi-TX fragment list "
                "(count/flags/null channel/EOB/SOB)";
        return BurstStatus::BrokenChain;
    }
    if (d_active_fault == BurstStatus::BrokenChain) {
        error = "broken chain (injected): fragment flags corrupted";
        return BurstStatus::BrokenChain;
    }
    if (!d_rx_armed || d_armed_index != cmd.schedule_index) {
        error = "broken chain: TX issued without armed RX for the "
                "same schedule index";
        return BurstStatus::BrokenChain;
    }
    if (cmd.tx_ticks <= d_device_ticks) {
        error = "late command: tx_ticks <= device time";
        return BurstStatus::LateCommand;
    }

    FakeBurstRecord rec;
    rec.schedule_index = cmd.schedule_index;
    rec.tx_channel_count = nch;
    rec.tx_samples_requested = cmd.total_samples;
    rec.tx_stitched_ch.assign(nch, std::vector<int16_t>{});
    bool first_call = true;
    uint64_t sent_total = 0;
    for (size_t i = 0; i < cmd.fragment_count; ++i) {
        const TxBurstFragment& f = cmd.tx_multi_fragments[i];
        uint64_t done = 0;
        while (done < f.count) {
            const uint64_t remaining = f.count - done;
            uint64_t chunk = remaining;
            if (d_cfg.max_io_chunk != 0 && chunk > d_cfg.max_io_chunk)
                chunk = d_cfg.max_io_chunk;
            unsigned call_flags = f.flags;
            if (!first_call)
                call_flags &= ~(kFlagTimeSpec | kFlagStartOfBurst);
            rec.tx_flags.push_back(static_cast<uint8_t>(call_flags));
            ++rec.tx_calls;
            if (chunk < remaining)
                ++rec.tx_reissues;
            for (size_t c = 0; c < nch; ++c) {
                const int16_t* base = f.tx_data[c];
                rec.tx_stitched_ch[c].insert(
                    rec.tx_stitched_ch[c].end(), base + done * 2,
                    base + (done + chunk) * 2);
            }
            done += chunk;
            sent_total += chunk;
            first_call = false;
            if (d_stop) {
                rec.tx_samples_sent = sent_total;
                rec.status = BurstStatus::StopDuringIo;
                rec.error = "stop during TX send (in flight)";
                rec.tx_stitched = rec.tx_stitched_ch[0];
                d_records[rec.schedule_index] = std::move(rec);
                return BurstStatus::StopDuringIo;
            }
        }
    }
    rec.tx_samples_sent = sent_total;
    rec.tx_stitched = rec.tx_stitched_ch[0]; // ch0 compat mirror

    BurstResult res;
    res.schedule_index = cmd.schedule_index;
    res.tx_ticks = cmd.tx_ticks;
    res.rx_ticks = d_pending_rx.rx_ticks;
    res.tx_samples_requested = cmd.total_samples;
    res.tx_samples_sent = sent_total;
    res.tx_channel_count = nch;
    res.tx_wire_samples_requested =
        cmd.total_samples * static_cast<uint64_t>(nch);
    res.tx_wire_samples_sent = sent_total * static_cast<uint64_t>(nch);
    res.rx_samples_requested = d_pending_rx.total_samples;

    if (d_active_fault == BurstStatus::Overflow ||
        d_active_fault == BurstStatus::StopDuringIo) {
        res.status = d_active_fault;
        res.error = fault_error_locked(d_active_fault);
        d_records[rec.schedule_index] = std::move(rec);
        d_results.emplace(cmd.schedule_index, res);
        d_rx_armed = false;
        d_cv.notify_all();
        return BurstStatus::Ok;
    }
    if (d_active_fault == BurstStatus::Timeout) {
        // RX never completes: no result queued; count the orphaned
        // command as unmatched (bounded).
        res.status = BurstStatus::Timeout;
        res.error = fault_error_locked(BurstStatus::Timeout);
        d_records[rec.schedule_index] = std::move(rec);
        d_rx_armed = false;
        if (d_unmatched_kept < kAsyncUnmatchedCap) {
            ++d_async.unmatched;
            ++d_unmatched_kept;
        } else {
            ++d_async.dropped;
        }
        d_cv.notify_all();
        return BurstStatus::Ok;
    }

    // Timed RX stream (same single-channel recv loop as legacy).
    bool rx_first_call = true;
    uint64_t received_total = 0;
    for (size_t i = 0; i < d_pending_rx.fragment_count; ++i) {
        const BurstFragment& f = d_pending_rx.fragments[i];
        uint64_t done = 0;
        while (done < f.count) {
            const uint64_t remaining = f.count - done;
            uint64_t chunk = remaining;
            if (d_cfg.max_io_chunk != 0 && chunk > d_cfg.max_io_chunk)
                chunk = d_cfg.max_io_chunk;
            unsigned call_flags = f.flags;
            if (!rx_first_call)
                call_flags &= ~(kFlagTimeSpec | kFlagStartOfBurst);
            rec.rx_flags.push_back(static_cast<uint8_t>(call_flags));
            ++rec.rx_calls;
            if (chunk < remaining)
                ++rec.rx_reissues;
            if (f.rx_data != nullptr) {
                for (uint64_t e = 0; e < chunk; ++e) {
                    const uint64_t pos = f.offset + done + e;
                    f.rx_data[(done + e) * 2] =
                        expected_rx_sample(cmd.schedule_index, pos * 2);
                    f.rx_data[(done + e) * 2 + 1] =
                        expected_rx_sample(cmd.schedule_index,
                                           pos * 2 + 1);
                }
                rec.rx_stitched.insert(
                    rec.rx_stitched.end(), f.rx_data + done * 2,
                    f.rx_data + (done + chunk) * 2);
            }
            done += chunk;
            received_total += chunk;
            rx_first_call = false;
            if (d_stop) {
                rec.rx_samples_received = received_total;
                rec.status = BurstStatus::StopDuringIo;
                rec.error = "stop during RX recv (in flight)";
                d_records[rec.schedule_index] = std::move(rec);
                return BurstStatus::StopDuringIo;
            }
        }
    }
    rec.rx_samples_received = received_total;
    rec.rx_time_ticks = d_pending_rx.rx_ticks;
    rec.status = (rec.tx_reissues + rec.rx_reissues) > 0
                     ? BurstStatus::PartialHandled
                     : BurstStatus::Ok;
    res.rx_time_ticks = d_pending_rx.rx_ticks;
    res.rx_samples_received = received_total;
    res.tx_reissues = rec.tx_reissues;
    res.rx_reissues = rec.rx_reissues;
    res.status = rec.status;
    ++d_async.ack;
    d_records[rec.schedule_index] = std::move(rec);
    d_results.emplace(cmd.schedule_index, res);
    d_rx_armed = false;
    d_device_ticks += d_cfg.device_time_auto_advance;
    d_cv.notify_all();
    return BurstStatus::Ok;
}

bool FakeTrxEchoBackend::valid_fragment_list(const BurstFragment* frags,
                                             size_t count)
{
    if (frags == nullptr || count == 0 ||
        count > support::kBurstMaxFragmentsPerBurst)
        return false;
    for (size_t i = 0; i < count; ++i) {
        const unsigned f = frags[i].flags;
        if (frags[i].count == 0)
            return false;
        if (i == 0) {
            if (!(f & kFlagTimeSpec) || !(f & kFlagStartOfBurst))
                return false; // first fragment: time spec + SOB
        } else if (f & (kFlagTimeSpec | kFlagStartOfBurst)) {
            return false; // SOB / time spec outside first fragment
        }
        if (i + 1 == count) {
            if (!(f & kFlagEndOfBurst))
                return false; // last fragment: EOB
        } else if (f & kFlagEndOfBurst) {
            return false; // EOB outside last fragment
        }
    }
    return true;
}

} // namespace radio
} // namespace openuwb
