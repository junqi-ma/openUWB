/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * FakeTrxEchoBackend — deterministic, allocation-tolerant CI backend for the
 * UWB EchoTimer (Radar Step 10).  Implements the same ITrxEchoBackend
 * contract the Step-11 UhdTrxEchoBackend implements, without any device or
 * wall-clock dependence.
 *
 * Behaviour:
 *  - Deterministic device time: d_device_ticks starts at
 *    device_time_start, is advanced by device_time_auto_advance after
 *    each completed burst, and can be driven explicitly by QA through
 *    set_device_time() (used to create expired grid slots / late
 *    commands).
 *  - Partial TX AND RX: max_io_chunk caps the elements transferred per
 *    internal send()/recv() call.  Calls that return fewer samples than
 *    requested count as partial re-issues (mirroring the UHD partial
 *    send/recv loop the Step-11 backend must implement).
 *  - Deterministic RX data: recv() fills the caller's buffers with
 *    expected_rx_sample(schedule_index, element), so QA can check the
 *    stitched RX sequence point-for-point.
 *  - One-shot fault injection per schedule index: late command, timeout
 *    (RX never completes), overflow, broken chain (fragment flags
 *    corrupted), stop-during-I/O.  Faults are reported as per-schedule-
 *    index results through the normal result path — never exceptions and
 *    never silently dropped.
 *  - stop-during-I/O: request_stop() wakes collect_result() waiters;
 *    incomplete bursts then report StopDuringIo, so block stop() can
 *    join its worker with I/O "in flight" without deadlocking.
 *
 * Declarations only: the implementation lives in
 * lib/radio/fake_trx_echo_backend.cc and is compiled into openuwb_radio.
 * This header stays excluded from the install tree (see
 * include/openuwb/CMakeLists.txt): it is a QA instrument, not public API.
 *
 * This backend may allocate inside issue/collect (stitched sample buffers,
 * flag sequences).
 */

#pragma once
#include <openuwb/support/api.h>
#include <openuwb/radio/trx_echo_backend.h>
#include <openuwb/support/burst_schedule_grid.h>

#include <array>
#include <openuwb/support/condition_variable.h>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace openuwb {
namespace radio {

class UWB_API FakeTrxEchoBackend : public ITrxEchoBackend
{
public:
    struct Config {
        // Per-call transfer cap for send/recv (forces partial TX AND RX
        // with re-issues).  0 = no cap (one call per fragment).
        uint64_t max_io_chunk = 0;
        // Initial device time; advanced by device_time_auto_advance after
        // each completed burst.  0 advance = QA drives the clock.
        int64_t device_time_start = 0;
        int64_t device_time_auto_advance = 0;
        // One-shot fault injection keyed by schedule index.  The fault is
        // consumed the first time that index is armed.
        std::map<uint64_t, BurstStatus> faults;
        // Capability report (QA only; no hardware involved).
        RadioDeviceModel device_model = RadioDeviceModel::Generic;
        double sample_rate_hz = 0.0;
        double master_clock_rate_hz = 0.0;
    };

    // Completed-burst QA record: exact sent/received counts, per-call
    // flag sequences (backend-seen SOB/EOB/time-spec), partial re-issue
    // counts and stitched sample sequences (point-for-point).
    struct FakeBurstRecord {
        uint64_t schedule_index = 0;
        BurstStatus status = BurstStatus::BackendError;
        uint64_t tx_samples_requested = 0; // per channel (== L)
        uint64_t tx_samples_sent = 0; // per channel
        uint64_t rx_samples_requested = 0;
        uint64_t rx_samples_received = 0;
        uint64_t tx_calls = 0;
        uint64_t rx_calls = 0;
        uint64_t tx_reissues = 0; // calls that returned fewer than requested
        uint64_t rx_reissues = 0;
        std::vector<uint8_t> tx_flags; // per-call flag bytes, issue order
        std::vector<uint8_t> rx_flags;
        std::vector<int16_t> tx_stitched; // ch0 (single-TX: the burst)
        std::vector<int16_t> rx_stitched;
        // Multi-TX (§5.2): per-channel stitched SC16 pairs; size ==
        // tx_channel_count.  Single-TX bursts keep tx_channel_count == 1
        // with tx_stitched_ch[0] == tx_stitched.
        size_t tx_channel_count = 1;
        std::vector<std::vector<int16_t>> tx_stitched_ch;
        int64_t rx_time_ticks = -1;
        std::string error;
    };

    explicit FakeTrxEchoBackend(const Config& cfg);

    // --- ITrxEchoBackend -------------------------------------------------
    bool prepare(std::string& error) override;
    BurstStatus issue_rx(const RxCommand& cmd, std::string& error) override;
    BurstStatus issue_tx(const TxCommand& cmd, std::string& error) override;
    bool collect_result(uint64_t schedule_index,
                        uint64_t wait_ms,
                        BurstResult& out) override;
    void abort_rx() override;
    void request_stop() override;
    bool stop_requested() const override;
    int64_t device_time_ticks() const override;
    BurstStatus tune(double freq_hz, std::string& error) override;
    BurstStatus tune_tx_channel(size_t logical_channel,
                                double hz,
                                double& actual_hz,
                                std::string& error) override;
    TxAsyncCounts tx_async_counts() const override;
    RadioDeviceCapabilities capabilities() const override;

    // --- QA introspection ---------------------------------------------------
    double center_freq_hz() const;
    std::vector<std::pair<size_t, double>> tx_tune_calls() const;
    double tx_channel_freq_hz(size_t logical_channel) const;

    // Inject unmatched async events (no time spec / startup); beyond the
    // bounded queue they count as dropped, never silently lost.
    static constexpr size_t kAsyncUnmatchedCap = 32;
    void inject_tx_async_unmatched(uint64_t n = 1);

    // Deterministic RX sample the fake device produces for one int16_t
    // element (`element` = 2 * sample_pos + {0,1}).
    static int16_t expected_rx_sample(uint64_t schedule_index,
                                      uint64_t element);

    void set_device_time(int64_t ticks);
    uint64_t collect_waiters() const;
    uint64_t abort_count() const;
    size_t burst_count() const;
    bool find_record(uint64_t schedule_index, FakeBurstRecord& out) const;

private:
    struct PendingRx {
        uint64_t schedule_index = 0;
        int64_t rx_ticks = 0;
        uint64_t total_samples = 0;
        BurstFragment fragments[support::kBurstMaxFragmentsPerBurst] = {};
        size_t fragment_count = 0;
    };

    void reset_locked();
    BurstStatus take_fault_locked(uint64_t schedule_index);
    const char* fault_error_locked(BurstStatus f) const;
    static bool valid_multitx_fragment_list(const TxBurstFragment* frags,
                                            size_t count,
                                            size_t nch);
    BurstStatus issue_tx_multi_locked(const TxCommand& cmd, std::string& error);
    static bool valid_fragment_list(const BurstFragment* frags, size_t count);

    Config d_cfg;
    mutable std::mutex d_mutex;
    support::ConditionVariable d_cv;

    bool d_prepared = false;
    bool d_stop = false;
    bool d_rx_armed = false;
    uint64_t d_armed_index = 0;
    BurstStatus d_active_fault = BurstStatus::Ok;
    int64_t d_device_ticks = 0;
    double d_center_freq_hz = 0.0;
    uint64_t d_collect_waiters = 0;
    uint64_t d_abort_count = 0;
    std::map<uint64_t, BurstResult> d_results;
    std::map<uint64_t, FakeBurstRecord> d_records;
    PendingRx d_pending_rx;
    // §5.5/5.6 state: per-logical-channel tune log + async counters.
    std::vector<std::pair<size_t, double>> d_tx_tune_calls;
    std::array<double, kEchoMaxTxChannels> d_tx_freqs_hz = {};
    TxAsyncCounts d_async;
    size_t d_unmatched_kept = 0; // bounded unmatched queue depth model
};

} // namespace radio
} // namespace openuwb
