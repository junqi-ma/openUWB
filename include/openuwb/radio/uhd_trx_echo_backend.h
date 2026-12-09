/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UhdTrxEchoBackend — ITrxEchoBackend implementation over a real
 * multi_usrp device (Radar Step 11).
 *
 * Same single multi_usrp device, one TX and one RX SC16 streamer
 * (cpu "s16" / otw "sc16"), driven by the EchoTimer scheduling worker:
 *
 *   issue_rx()     rx_streamer->issue_stream_cmd(STREAM_MODE_NUM_SAMPS_AND_DONE,
 *                  stream_now=false, time_spec=rx_ticks)  — armed FIRST
 *   issue_tx()     tx_streamer send() loop over all fragments; the first
 *                  send call carries has_time_spec + start_of_burst; a
 *                  dedicated zero-length send with end_of_burst=true
 *                  terminates the burst after ALL data samples were
 *                  accepted (partial sends re-issued; data calls never
 *                  claim EOB); pending TX async metadata is drained
 *                  (time error → late_command, underflow/seq →
 *                  backend_error)
 *   collect_result() blocking rx_streamer recv() loop until the window is
 *                  complete or the wait budget expires; per-call timeout,
 *                  partial recvs re-issued; rx error codes mapped to per-
 *                  burst statuses (timeout/overflow/late_command/
 *                  broken_chain); first-packet time_spec becomes
 *                  rx_time_ticks; request_stop() wakes the loop and the
 *                  burst reports StopDuringIo
 *   abort_rx()     issue_stream_cmd(STREAM_MODE_STOP_CONTINUOUS)
 *
 * prepare() creates the device, applies clock/time/antenna/frequency/gain
 * configuration, sets the requested radio rate on both directions (any finite
 * positive rate is accepted; the DSP/PHY/runtime resampler whitelist owns the
 * native set) and READS IT BACK STRICTLY — a silent UHD coercion is a hard
 * prepare failure.  A missing/unreachable device is reported as
 * "device unavailable: ..." through prepare(error) — never a throw across
 * the ITrxEchoBackend interface and never a crash.
 *
 * Semantics references (local source, recorded in the Step 11 report):
 *   gr-uhd/lib/usrp_sink_impl.cc   tx tags → tx_metadata (SOB/EOB/time),
 *                                  async_event_loop EVENT_CODE_* mapping
 *   gr-uhd/lib/usrp_source_impl.cc stream_cmd NUM_SAMPS_AND_DONE timed
 *                                  burst, recv() ERROR_CODE_* mapping
 *   gr-radar/lib/usrp_echotimer_cc_impl.cc timed-burst geometry (TX/RX on
 *                                  one time base; RX command before TX)
 *
 * This header requires the UHD headers and is only compiled when the
 * build has UHD enabled (UWB_HAVE_UHD defined by CMake).
 */

#pragma once
#ifndef UWB_HAVE_UHD
#error \
    "uhd_burst_backend.h requires UHD support (build with UHD found; "\
"ENABLE_UHD_BACKEND). The rest of openUWB builds and tests without UHD."
#endif

#include <openuwb/support/api.h>
#include <openuwb/radio/trx_echo_backend.h>
#include <openuwb/radio/uhd_config.h>

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace openuwb {
namespace radio {

namespace detail {
class UhdDeviceSession;
} // namespace detail

class UWB_API UhdTrxEchoBackend : public radio::ITrxEchoBackend
{
public:
    // Config is validated once here (invalid_argument on violation) and
    // frozen; the device is NOT touched by the constructor — prepare()
    // opens it, so a factory-built backend is always safe to construct
    // without hardware.
    explicit UhdTrxEchoBackend(const UhdBurstBackendConfig& cfg);
    // Share one already-prepared device session (single-board RX+TX).
    UhdTrxEchoBackend(const UhdBurstBackendConfig& cfg,
                      std::shared_ptr<detail::UhdDeviceSession> session);

    ~UhdTrxEchoBackend() override;

    // --- ITrxEchoBackend (see uwb_echo_burst_backend.h) ------------------

    bool prepare(std::string& error) override;
    radio::BurstStatus issue_rx(const radio::RxCommand& cmd,
                               std::string& error) override;
    radio::BurstStatus issue_tx(const radio::TxCommand& cmd,
                               std::string& error) override;
    bool collect_result(uint64_t schedule_index,
                        uint64_t wait_ms,
                        radio::BurstResult& out) override;
    void abort_rx() override;
    void request_stop() override;
    bool stop_requested() const override;
    int64_t device_time_ticks() const override;
    radio::BurstStatus tune(double freq_hz, std::string& error) override;

    // --- Multi-TX (X410 dual-TX M2; planning §5.1/§5.2/§5.5/§5.6) -----------
    //
    // Number of configured TX channels (1 = legacy single-TX).  Resolved
    // from the frozen config — no device needed, safe before prepare().
    size_t tx_channel_count() const;

    // Jammer-only retune (§5.5): tune logical TX channel [0, count),
    // mapped onto the configured physical channel; the sense TX and RX
    // are left untouched.  The caller (EchoTimer) serializes this at a
    // burst boundary — never concurrent with issue_*/collect_result, and
    // the radio worker keeps the single-threaded send contract.
    radio::BurstStatus tune_tx_channel(size_t logical_channel,
                                      double hz,
                                      double& actual_hz,
                                      std::string& error) override;

    // Cumulative TX async counters (§5.6 snapshot; thread-safe).
    radio::TxAsyncCounts tx_async_counts() const override;

    // Device capabilities reported from the prepared device.
    RadioDeviceCapabilities capabilities() const override;

    // Last frequency read back from the device by tune()/prepare().
    double center_freq_hz() const;

    const UhdBurstBackendConfig& config() const { return d_cfg_; }

private:
    // PIMPL: all UHD types stay out of this header (and out of every
    // non-UHD TU).
    struct Impl;
    std::unique_ptr<Impl> d_impl_;

    UhdBurstBackendConfig d_cfg_;
    // Sticky stop flag (mirrors FakeTrxEchoBackend semantics: set by
    // request_stop() at any lifecycle point — even before prepare() —
    // and cleared by a fresh prepare()).
    std::atomic<bool> d_stop_requested_{ false };
    // Optional shared device session (see detail::UhdDeviceSession).
    std::shared_ptr<detail::UhdDeviceSession> d_shared_session_;
    // Last prepared capabilities (neutral default until prepare()).
    RadioDeviceCapabilities d_caps_;
};

} // namespace radio
} // namespace openuwb

