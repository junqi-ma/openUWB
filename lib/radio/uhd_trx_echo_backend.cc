/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UhdTrxEchoBackend implementation.  Built ONLY when CMake found UHD
 * (ENABLE_UHD_BACKEND); the rest of gr-uwb (Phase A, EchoTimer, fake
 * backend, all other QA) builds and tests without this TU.
 *
 * Threading: the EchoTimer scheduling worker drives issue_rx → issue_tx →
 * collect_result sequentially (all data I/O on one thread); one dedicated
 * async-event thread (owned by detail::UhdTxAsyncMonitor, started in
 * prepare(), mirroring gr-uhd usrp_sink_impl::async_event_loop) polls the
 * TX streamer's async metadata queue (recv_async_msg, 100 ms) and records
 * non-ack events.  collect_result() attributes TIME_ERROR/underflow/seq
 * events to the in-flight burst by matching the event's device time ticks
 * against the burst TX ticks, so a TX late-command reported around the RX
 * window end is still mapped onto the correct burst.
 *
 * EOB handling: data send() calls never claim end_of_burst (a partial
 * send() must never have declared EOB); after every data sample has been
 * accepted, a dedicated zero-length send() with end_of_burst=true
 * terminates the burst — the same mechanism gr-uhd usrp_sink uses to
 * terminate bursts (stop() sends a 0-length EOB packet).
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <openuwb/radio/uhd_trx_echo_backend.h>
#include <openuwb/radio/echo_multitx.h> // radio::kEchoMaxTxChannels (hot-path array bound)

#include "uhd/uhd_device_session.h"
#include "uhd/uhd_tx_async_monitor.h"

// UHD 4.1 header layout (pre-4.2): combined uhd/stream.hpp holds both
// streamers, uhd/types/metadata.hpp holds rx_metadata_t/async_metadata_t.
// Newer UHD layouts keep these names at the same paths via compat shim
// headers, so this include set stays valid across 4.x.
#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace openuwb {
namespace radio {

// ---------------------------------------------------------------------------
// ABI cross-checks: the UHD-free mappings in uwb_uhd_backend_config.h rely
// on these stable integer values; if a future UHD changes them, this TU
// fails to compile instead of silently mis-mapping.
// ---------------------------------------------------------------------------
static_assert(static_cast<int32_t>(::uhd::rx_metadata_t::ERROR_CODE_NONE) ==
                  kUhdRxErrorNone,
              "UHD rx error ABI changed (none)");
static_assert(
    static_cast<int32_t>(::uhd::rx_metadata_t::ERROR_CODE_TIMEOUT) ==
        kUhdRxErrorTimeout,
    "UHD rx error ABI changed (timeout)");
static_assert(
    static_cast<int32_t>(::uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) ==
        kUhdRxErrorOverflow,
    "UHD rx error ABI changed (overflow)");
static_assert(
    static_cast<int32_t>(::uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND) ==
        kUhdRxErrorLateCommand,
    "UHD rx error ABI changed (late command)");
static_assert(
    static_cast<int32_t>(::uhd::rx_metadata_t::ERROR_CODE_BROKEN_CHAIN) ==
        kUhdRxErrorBrokenChain,
    "UHD rx error ABI changed (broken chain)");
static_assert(
    static_cast<uint32_t>(::uhd::async_metadata_t::EVENT_CODE_BURST_ACK) ==
        kUhdAsyncBurstAck,
    "UHD tx async ABI changed (burst ack)");
static_assert(
    static_cast<uint32_t>(::uhd::async_metadata_t::EVENT_CODE_UNDERFLOW) ==
        kUhdAsyncUnderflow,
    "UHD tx async ABI changed (underflow)");
static_assert(
    static_cast<uint32_t>(::uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR) ==
        kUhdAsyncSeqError,
    "UHD tx async ABI changed (seq error)");
static_assert(
    static_cast<uint32_t>(::uhd::async_metadata_t::EVENT_CODE_TIME_ERROR) ==
        kUhdAsyncTimeError,
    "UHD tx async ABI changed (time error)");
static_assert(
    static_cast<uint32_t>(
        ::uhd::async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET) ==
        kUhdAsyncUnderflowInPacket,
    "UHD tx async ABI changed (underflow in packet)");
static_assert(
    static_cast<uint32_t>(
        ::uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR_IN_BURST) ==
        kUhdAsyncSeqErrorInBurst,
    "UHD tx async ABI changed (seq error in burst)");

namespace {

// Worker-owned fixed drain target for collect_result() (no hot-path vector).
constexpr size_t kCollectEvents = 128;

std::string uhd_error_string(const std::string& context,
                             const std::exception& e)
{
    std::ostringstream os;
    os << context << ": " << e.what();
    return os.str();
}

int64_t async_event_ticks(const ::uhd::async_metadata_t& md, double rate_hz)
{
    if (!md.has_time_spec)
        return -1;
    int64_t ticks = -1;
    if (!ticks_from_time_parts(md.time_spec.get_full_secs(),
                               md.time_spec.get_frac_secs(), rate_hz,
                               ticks))
        return -1;
    return ticks;
}

// --- Multi-TX channel resolution ------------------------------------------
// Effective per-channel prepare truth (§5.1): tx_channels when non-empty,
// else the legacy single-TX scalars (exactly today's prepare() semantics).
// Only prepare() may allocate (std::vector); the hot path uses the frozen
// Impl map below.
struct ResolvedTxChannel {
    size_t phys_channel = 0;
    std::string antenna;
    double gain_db = -1.0;
    double freq_hz = 0.0;
};

bool resolve_tx_channels(const UhdBurstBackendConfig& cfg,
                         std::vector<ResolvedTxChannel>& out,
                         std::string& error)
{
    out.clear();
    if (!cfg.tx_channels.empty()) {
        if (cfg.tx_channels.size() > radio::kEchoMaxTxChannels) {
            error = "too many TX channels";
            return false;
        }
        for (const auto& e : cfg.tx_channels) {
            ResolvedTxChannel r;
            r.phys_channel = e.channel;
            r.antenna = e.antenna;
            r.gain_db = e.gain_db;
            r.freq_hz = e.center_freq_hz;
            out.push_back(r);
        }
    }
    if (out.empty()) {
        ResolvedTxChannel r;
        r.phys_channel = cfg.tx_channel;
        r.antenna = cfg.tx_antenna;
        r.gain_db = cfg.tx_gain_db;
        r.freq_hz = cfg.center_freq_hz;
        out.push_back(r);
    }
    // Defensive re-check (validate_* owns the full contract; prepare never
    // trusts it blindly): physical channels unique, freq/gain sane.
    for (size_t i = 0; i < out.size(); ++i) {
        for (size_t j = i + 1; j < out.size(); ++j) {
            if (out[i].phys_channel == out[j].phys_channel) {
                error = "duplicate TX physical channel";
                return false;
            }
        }
        if (!std::isfinite(out[i].freq_hz) || out[i].freq_hz < 0.0) {
            error = "TX channel frequency must be >= 0 and finite";
            return false;
        }
        if (!std::isfinite(out[i].gain_db)) {
            error = "TX channel gain must be finite (negative = not set)";
            return false;
        }
        if (out[i].gain_db >= 0.0 && out[i].gain_db > 120.0) {
            error = "TX channel gain must be <= 120 when set";
            return false;
        }
    }
    return true;
}

// TxBurstFragment flag contract (§5.2): the same SOB/time-spec/EOB
// placement rules as validate_fragment_flags, plus one rule the single
// path cannot express — every configured channel must carry a non-null
// slice for every fragment (equal-length buffers per send).
bool validate_tx_multi_flags(const radio::TxBurstFragment* frags,
                             size_t count,
                             size_t expect_channels,
                             std::string& error)
{
    auto fail = [&](const char* what) {
        error = what;
        return false;
    };
    if (frags == nullptr || count == 0 ||
        count > support::kBurstMaxFragmentsPerBurst)
        return fail("empty or oversized TX fragment list");
    if (expect_channels == 0 ||
        expect_channels > radio::kEchoMaxTxChannels)
        return fail("TX channel count out of range");
    for (size_t i = 0; i < count; ++i) {
        const unsigned f = frags[i].flags;
        if (frags[i].count == 0)
            return fail("TX fragment with zero samples");
        for (size_t c = 0; c < expect_channels; ++c) {
            if (frags[i].tx_data[c] == nullptr)
                return fail("TX fragment has null data on a channel");
        }
        if (i == 0) {
            if (!(f & radio::kFlagTimeSpec) || !(f & radio::kFlagStartOfBurst))
                return fail("first TX fragment lacks time spec + SOB");
        } else if (f & (radio::kFlagTimeSpec | radio::kFlagStartOfBurst)) {
            return fail("SOB / time spec outside the first TX fragment");
        }
        if (i + 1 == count) {
            if (!(f & radio::kFlagEndOfBurst))
                return fail("last TX fragment lacks EOB");
        } else if (f & radio::kFlagEndOfBurst) {
            return fail("EOB outside the last TX fragment");
        }
    }
    return true;
}

// Unified single/multi-channel fragment send (planning §4.4).  Both the
// legacy single-TX and the multi-TX path execute EXACTLY this contract for
// nch == 1 and nch > 1: nch pointer slots per send (no hot-path allocation),
// time spec + SOB only on the burst's first call, no data call carries EOB,
// and a partial send re-issues ALL channels from the same `done` cursor.
// Returns false (with `error`) when the tx_ticks cannot be represented.
bool send_fragment_channels(::uhd::tx_streamer::sptr& tx_stream,
                            const int16_t* const* bases, size_t nch,
                            uint64_t count, unsigned flags, int64_t tx_ticks,
                            double rate_hz, double timeout_s,
                            bool& first_send_call, uint64_t& sent_total,
                            std::string& error)
{
    uint64_t done = 0;
    while (done < count) {
        const uint64_t remaining = count - done;
        ::uhd::tx_metadata_t md;
        if (first_send_call && (flags & radio::kFlagTimeSpec)) {
            int64_t full = 0;
            double frac = 0.0;
            if (!time_parts_from_ticks(tx_ticks, rate_hz, full, frac)) {
                error = "tx_ticks out of representable device time range";
                return false;
            }
            md.has_time_spec = true;
            md.time_spec = ::uhd::time_spec_t(full, frac);
        }
        if (first_send_call && (flags & radio::kFlagStartOfBurst))
            md.start_of_burst = true;

        // Fixed stack pointer array; buffers.size() == nch (1 for the
        // legacy path).  Zero heap allocation on the hot path.
        std::array<const void*, radio::kEchoMaxTxChannels> buffs{};
        for (size_t c = 0; c < nch; ++c)
            buffs[c] = static_cast<const void*>(bases[c] + done * 2);
        const size_t ntransfered = tx_stream->send(
            ::uhd::ref_vector<const void*>(buffs.data(), nch), remaining, md,
            timeout_s);
        first_send_call = false;
        done += ntransfered;
        sent_total += ntransfered;
    }
    return true;
}

} // namespace

struct UhdTrxEchoBackend::Impl
{
    std::shared_ptr<detail::UhdDeviceSession> session;
    ::uhd::tx_streamer::sptr tx_stream;
    ::uhd::rx_streamer::sptr rx_stream;

    // Frozen TX channel map (prepare-time; worker read-only afterwards):
    // logical index [0, tx_channel_count) → physical device channel.
    std::array<size_t, radio::kEchoMaxTxChannels> tx_phys_channels = {};
    size_t tx_channel_count = 0;
    // Per-logical-channel TX frequency actually read back from the device
    // by prepare()/tune_tx_channel() (0 = untouched).
    std::array<double, radio::kEchoMaxTxChannels> tx_actual_freq_hz = {};

    // Armed RX state (issue_rx → collect_result, worker thread only).
    bool rx_armed = false;
    uint64_t armed_index = 0;
    int64_t armed_rx_ticks = 0; // commanded RX window start (ticks)
    uint64_t armed_total_samples = 0;
    int16_t* rx_base = nullptr; // burst-linear write base (fixed scratch)

    // In-flight TX state for event attribution and result reporting
    // (worker thread only).  Requested/sent stay PER-CHANNEL (== L); the
    // wire (transport) totals are channels × per-channel, folded in
    // collect_result().
    uint64_t pending_tx_ticks = 0;
    uint64_t pending_tx_sent = 0;
    uint64_t pending_tx_requested = 0;
    size_t pending_tx_channels = 0;

    // Last frequency applied through tune()/prepare() (read back from the
    // device); atomic because the setter runs on the caller thread while
    // the scheduler worker runs the bursts.  Jammer-only tune_tx_channel()
    // deliberately leaves this co-tuned sense/RX reference untouched.
    std::atomic<double> center_freq_hz{ 0.0 };

    // Shared single-thread async-metadata monitor (§5.6).
    detail::UhdTxAsyncMonitor async;

    ~Impl() { async.stop(); }
};

// ---------------------------------------------------------------------------
// Construction / destruction
// ---------------------------------------------------------------------------

UhdTrxEchoBackend::UhdTrxEchoBackend(const UhdBurstBackendConfig& cfg)
    : d_cfg_(cfg)
{
    std::string err;
    if (!validate_uhd_burst_backend_config(cfg, &err))
        throw std::invalid_argument("UhdTrxEchoBackend: " + err);
}

UhdTrxEchoBackend::UhdTrxEchoBackend(
    const UhdBurstBackendConfig& cfg,
    std::shared_ptr<detail::UhdDeviceSession> session)
    : d_cfg_(cfg), d_shared_session_(std::move(session))
{
    std::string err;
    if (!validate_uhd_burst_backend_config(cfg, &err))
        throw std::invalid_argument("UhdTrxEchoBackend: " + err);
}

UhdTrxEchoBackend::~UhdTrxEchoBackend()
{
    if (d_impl_)
        d_impl_->async.stop();
}

// ---------------------------------------------------------------------------
// prepare()
// ---------------------------------------------------------------------------

bool UhdTrxEchoBackend::prepare(std::string& error)
{
    std::string err;
    if (!validate_uhd_burst_backend_config(d_cfg_, &err)) {
        error = "invalid backend config: " + err;
        return false;
    }

    // Restart semantics: a fresh prepare() clears a previous request_stop
    // (the block calls request_stop() before every start()).
    d_stop_requested_.store(false, std::memory_order_release);

    // Keep a possibly shared session across prepare() restarts.
    std::shared_ptr<detail::UhdDeviceSession> shared = d_shared_session_;
    if (d_impl_) {
        if (d_impl_->session)
            shared = d_impl_->session;
        d_impl_->async.stop();
        d_impl_.reset();
    }

    auto impl = std::make_unique<Impl>();

    try {
        // Device creation: a missing/unreachable USRP is the expected,
        // clearly-reported condition on machines with UHD but no hardware.
        if (shared) {
            impl->session = shared;
        } else {
            detail::UhdSessionOptions opts;
            opts.device_args = d_cfg_.device_args;
            opts.clock_source = d_cfg_.clock_source;
            opts.time_source = d_cfg_.time_source;
            impl->session = detail::UhdDeviceSession::make(opts, error);
            if (!impl->session)
                return false;
        }
        auto dev = impl->session->device();

        if (d_cfg_.master_clock_rate_hz > 0.0 &&
            !impl->session->set_master_clock_rate(
                d_cfg_.master_clock_rate_hz, /*mboard=*/0, error)) {
            return false;
        }

        // Resolve the effective TX channel list (§5.1; legacy single-TX
        // scalars when tx_channels is empty).
        std::vector<ResolvedTxChannel> txs;
        {
            std::string cfg_err;
            if (!resolve_tx_channels(d_cfg_, txs, cfg_err)) {
                error = std::string("invalid TX channel config: ") + cfg_err;
                return false;
            }
        }
        const size_t ntx = txs.size();

        // Strict sample-rate contract on EVERY TX channel plus RX: set,
        // then read back, then reject any silent coercion.
        for (const auto& t : txs) {
            double tx_rate = 0.0;
            if (!impl->session->set_tx_rate(
                    d_cfg_.sample_rate_hz, t.phys_channel,
                    d_cfg_.rate_tolerance_rel, d_cfg_.allow_rate_coercion,
                    error, &tx_rate)) {
                return false;
            }
        }
        if (!impl->session->set_rx_rate(
                d_cfg_.sample_rate_hz, d_cfg_.rx_channel,
                d_cfg_.rate_tolerance_rel, d_cfg_.allow_rate_coercion,
                error)) {
            return false;
        }

        // Per-channel TX frequencies (0 = leave untouched, mirroring the
        // legacy center_freq_hz == 0 sentinel).  The RX keeps the
        // deliberate rx_freq_offset_hz off the SENSE (logical-0) reference
        // (see UhdBurstBackendConfig); legacy single-TX resolves to exactly
        // today's co-tuned behavior.
        for (const auto& t : txs) {
            if (t.freq_hz > 0.0) {
                dev->set_tx_freq(::uhd::tune_request_t(t.freq_hz),
                                 t.phys_channel);
            }
        }
        if (txs[0].freq_hz > 0.0) {
            dev->set_rx_freq(
                ::uhd::tune_request_t(txs[0].freq_hz +
                                      d_cfg_.rx_freq_offset_hz),
                d_cfg_.rx_channel);
            // "Center" is the co-tuned sense reference: strip the
            // deliberate RX offset back out of the readback average.
            impl->center_freq_hz.store(
                0.5 * (dev->get_tx_freq(txs[0].phys_channel) +
                       dev->get_rx_freq(d_cfg_.rx_channel) -
                       d_cfg_.rx_freq_offset_hz));
        }
        for (const auto& t : txs) {
            if (t.gain_db >= 0.0)
                dev->set_tx_gain(t.gain_db, t.phys_channel);
            if (!t.antenna.empty())
                dev->set_tx_antenna(t.antenna, t.phys_channel);
        }
        if (d_cfg_.rx_gain_db >= 0.0)
            dev->set_rx_gain(d_cfg_.rx_gain_db, d_cfg_.rx_channel);
        if (!d_cfg_.rx_antenna.empty())
            dev->set_rx_antenna(d_cfg_.rx_antenna, d_cfg_.rx_channel);

        // Same device, one multi-channel TX SC16 streamer plus one RX SC16
        // streamer (cpu s16 / otw sc16 — the production native wire
        // format).  channels=[sense, jam, ...] in logical order.
        std::vector<size_t> tx_channels;
        tx_channels.reserve(ntx);
        for (const auto& t : txs)
            tx_channels.push_back(t.phys_channel);
        ::uhd::stream_args_t tx_args = impl->session->make_stream_args(
            "sc16", "sc16", tx_channels, d_cfg_.transport);
        impl->tx_stream = dev->get_tx_stream(tx_args);
        ::uhd::stream_args_t rx_args = impl->session->make_stream_args(
            "sc16", "sc16",
            std::vector<size_t>{ d_cfg_.rx_channel }, d_cfg_.transport);
        impl->rx_stream = dev->get_rx_stream(rx_args);
        if (!impl->tx_stream || !impl->rx_stream) {
            error = "failed to create SC16 TX/RX streamers";
            return false;
        }
        // The streamer must expose exactly the requested channel count —
        // a coerced single-channel streamer under a dual-TX schedule
        // would silently misdeliver the jammer row.
        const size_t streamer_nch = impl->tx_stream->get_num_channels();
        if (streamer_nch != ntx) {
            std::ostringstream os;
            os << "TX streamer channel count mismatch: requested=" << ntx
               << " streamer=" << streamer_nch;
            error = os.str();
            return false;
        }
        for (size_t i = 0; i < ntx; ++i)
            impl->tx_phys_channels[i] = txs[i].phys_channel;
        impl->tx_channel_count = ntx;

        // Re-assert every configured TX frequency AFTER the multi-channel
        // streamer exists and verify each readback strictly (§5.1 per-TX
        // frequency contract).  On the X410 the NCO/LO solution for a
        // second TX channel is not fully committed by the prepare-time
        // set_tx_freq alone: measured 2026-09-19, a fixed jammer CFO
        // programmed only here misses the narrow repetition-average null
        // (floor +7.9 dB) while the SAME frequency reached through a
        // runtime tune_tx_channel reaches the full null (+0.1 dB), with
        // identical get_tx_freq readbacks.  Re-applying after streamer
        // creation makes the arm-time state match the retune state.
        for (const auto& t : txs) {
            if (t.freq_hz > 0.0) {
                dev->set_tx_freq(::uhd::tune_request_t(t.freq_hz),
                                 t.phys_channel);
            }
        }
        for (size_t i = 0; i < ntx; ++i) {
            if (!(txs[i].freq_hz > 0.0))
                continue; // 0 = leave untouched (legacy sentinel)
            double got = 0.0;
            if (!impl->session->tune_tx(txs[i].freq_hz, txs[i].phys_channel,
                                        kUhdTxFreqReadbackTolHz, error,
                                        &got)) {
                return false;
            }
            impl->tx_actual_freq_hz[i] = got;
        }

        // Capabilities from the prepared device.
        d_caps_ = impl->session->capabilities();
        if (d_cfg_.device_model != RadioDeviceModel::AutoDetect) {
            d_caps_.model = d_cfg_.device_model;
            d_caps_.rx_samples_per_cycle =
                default_rx_samples_per_cycle(d_cfg_.device_model);
        }
        d_caps_.actual_rx_rate_hz =
            impl->session->capabilities().actual_rx_rate_hz;
        d_caps_.actual_tx_rate_hz =
            impl->session->capabilities().actual_tx_rate_hz;
        d_caps_.rx_max_num_samps = impl->rx_stream->get_max_num_samps();
        d_caps_.tx_max_num_samps = impl->tx_stream->get_max_num_samps();
    } catch (const std::exception& e) {
        error = uhd_error_string("device configuration failed", e);
        return false;
    }

    // Reset all per-burst state (restart-safe; the block calls prepare()
    // on every start()).
    impl->rx_armed = false;
    impl->armed_index = 0;
    impl->armed_total_samples = 0;
    impl->rx_base = nullptr;
    impl->pending_tx_ticks = 0;
    impl->pending_tx_sent = 0;
    impl->pending_tx_requested = 0;
    impl->pending_tx_channels = 0;
    impl->async.reset();

    d_impl_ = std::move(impl);
    d_impl_->async.start(d_impl_->tx_stream, d_cfg_.sample_rate_hz);
    return true;
}

// ---------------------------------------------------------------------------
// issue_rx(): arm the timed RX stream command FIRST
// ---------------------------------------------------------------------------

radio::BurstStatus UhdTrxEchoBackend::issue_rx(const radio::RxCommand& cmd,
                                               std::string& error)
{
    if (!d_impl_ || !d_impl_->rx_stream) {
        error = "backend not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (stop_requested()) {
        error = "backend stopped";
        return radio::BurstStatus::StopDuringIo;
    }
    Impl& impl = *d_impl_;

    std::string flag_err;
    if (!validate_fragment_flags(cmd.fragments, cmd.fragment_count,
                                 &flag_err)) {
        error = std::string("broken chain: ") + flag_err;
        return radio::BurstStatus::BrokenChain;
    }

    // Timed NUM_SAMPS_AND_DONE command (gr-uhd usrp_source_impl
    // issue_stream_cmd semantics).  The RX command is armed BEFORE the TX
    // burst so the device has the RX schedule committed when the TX
    // window fires.
    try {
        int64_t full = 0;
        double frac = 0.0;
        if (!time_parts_from_ticks(cmd.rx_ticks, d_cfg_.sample_rate_hz,
                                   full, frac)) {
            error = "rx_ticks out of representable device time range";
            return radio::BurstStatus::BackendError;
        }
        ::uhd::stream_cmd_t stream_cmd(
            ::uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
        stream_cmd.num_samps = cmd.total_samples;
        stream_cmd.stream_now = false;
        stream_cmd.time_spec = ::uhd::time_spec_t(full, frac);
        impl.rx_stream->issue_stream_cmd(stream_cmd);
    } catch (const std::exception& e) {
        error = uhd_error_string("issue_stream_cmd(NUM_SAMPS_AND_DONE)", e);
        return radio::BurstStatus::BackendError;
    }

    // Arm state for collect_result (burst-linear write base; the planned
    // fragments are contiguous spans of the fixed RX scratch).
    if (cmd.fragment_count == 0 || cmd.fragments == nullptr ||
        cmd.fragments[0].rx_data == nullptr) {
        error = "rx fragment list has no data buffer";
        return radio::BurstStatus::BackendError;
    }
    impl.rx_armed = true;
    impl.armed_index = cmd.schedule_index;
    impl.armed_rx_ticks = cmd.rx_ticks;
    impl.armed_total_samples = cmd.total_samples;
    impl.rx_base = cmd.fragments[0].rx_data -
                   cmd.fragments[0].offset * 2; // burst-linear base
    return radio::BurstStatus::Ok;
}

// ---------------------------------------------------------------------------
// issue_tx(): send loop over all planned fragments
// ---------------------------------------------------------------------------

radio::BurstStatus UhdTrxEchoBackend::issue_tx(const radio::TxCommand& cmd,
                                               std::string& error)
{
    if (!d_impl_ || !d_impl_->tx_stream) {
        error = "backend not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (stop_requested()) {
        error = "backend stopped";
        return radio::BurstStatus::StopDuringIo;
    }
    Impl& impl = *d_impl_;
    const size_t nch = impl.tx_channel_count;
    if (nch == 0 || nch > radio::kEchoMaxTxChannels) {
        error = "backend not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (cmd.tx_channel_count == 0) {
        error = "broken chain: TX command has zero channels";
        return radio::BurstStatus::BackendError;
    }
    if (cmd.tx_channel_count != nch) {
        std::ostringstream os;
        os << "TX channel count mismatch: command=" << cmd.tx_channel_count
           << " backend=" << nch;
        error = os.str();
        return radio::BurstStatus::BackendError;
    }

    if (!impl.rx_armed || impl.armed_index != cmd.schedule_index) {
        error = "broken chain: TX issued without armed RX for the same "
                "schedule index";
        return radio::BurstStatus::BrokenChain;
    }

    // Single-TX legacy path: validate the classic fragment list now so
    // the multi-TX branch below owns the TxBurstFragment contract only.
    if (nch == 1) {
        if (cmd.fragment_count == 0 || cmd.fragments == nullptr) {
            error = "broken chain: empty TX fragment list";
            return radio::BurstStatus::BrokenChain;
        }
        std::string flag_err;
        if (!validate_fragment_flags(cmd.fragments, cmd.fragment_count,
                                     &flag_err)) {
            error = std::string("broken chain: ") + flag_err;
            return radio::BurstStatus::BrokenChain;
        }
    }

    uint64_t sent_total = 0; // per-channel accepted samples (== L on Ok)
    bool first_send_call = true;
    bool saw_eob_flag = false;
    try {
        if (nch == 1) {
            for (size_t i = 0; i < cmd.fragment_count; ++i) {
                const radio::BurstFragment& f = cmd.fragments[i];
                if (f.tx_data == nullptr || f.count == 0) {
                    error = "broken chain: TX fragment has no data";
                    return radio::BurstStatus::BrokenChain;
                }
                if (f.flags & radio::kFlagEndOfBurst)
                    saw_eob_flag = true;
                std::array<const int16_t*, 1> bases{ f.tx_data };
                if (!send_fragment_channels(
                        impl.tx_stream, bases.data(), 1, f.count, f.flags,
                        cmd.tx_ticks, d_cfg_.sample_rate_hz,
                        d_cfg_.send_timeout_s, first_send_call, sent_total,
                        error)) {
                    return radio::BurstStatus::BackendError;
                }
            }
        } else {
            // Multi-TX path (§5.2): validate the multi-channel flag/null
            // contract, then execute the SAME unified send helper with nch
            // pointer slots per fragment (every send carries
            // buffers.size() == tx_channel_count with IDENTICAL
            // nsamps_per_buff; one `done` cursor stays exact).
            std::string flag_err;
            if (!validate_tx_multi_flags(cmd.tx_multi_fragments,
                                         cmd.fragment_count, nch,
                                         flag_err)) {
                error = std::string("broken chain: ") + flag_err;
                return radio::BurstStatus::BrokenChain;
            }
            for (size_t i = 0; i < cmd.fragment_count; ++i) {
                const radio::TxBurstFragment& f = cmd.tx_multi_fragments[i];
                if (f.flags & radio::kFlagEndOfBurst)
                    saw_eob_flag = true;
                std::array<const int16_t*, radio::kEchoMaxTxChannels> bases{};
                for (size_t c = 0; c < nch; ++c)
                    bases[c] = f.tx_data[c];
                if (!send_fragment_channels(
                        impl.tx_stream, bases.data(), nch, f.count, f.flags,
                        cmd.tx_ticks, d_cfg_.sample_rate_hz,
                        d_cfg_.send_timeout_s, first_send_call, sent_total,
                        error)) {
                    return radio::BurstStatus::BackendError;
                }
            }
        }

        // Burst termination: a dedicated zero-length send with EOB (the
        // gr-uhd usrp_sink stop() mechanism).  Exactly one EOB, after ALL
        // channels' data samples were accepted — immune to partial sends.
        if (saw_eob_flag) {
            ::uhd::tx_metadata_t md;
            md.end_of_burst = true;
            std::array<const void*, radio::kEchoMaxTxChannels> buffs{};
            impl.tx_stream->send(
                ::uhd::ref_vector<const void*>(buffs.data(), nch), 0, md,
                d_cfg_.send_timeout_s);
        }
    } catch (const std::exception& e) {
        error = uhd_error_string("tx_streamer::send", e);
        return radio::BurstStatus::BackendError;
    }

    impl.pending_tx_ticks = static_cast<uint64_t>(cmd.tx_ticks);
    impl.pending_tx_sent = sent_total;
    impl.pending_tx_requested = cmd.total_samples;
    impl.pending_tx_channels = nch;

    // Non-blocking async drain: pick up an event already queued (e.g. an
    // immediately-detected late command).  The async thread keeps
    // draining; attribution happens in collect_result.
    ::uhd::async_metadata_t amd;
    if (impl.tx_stream->recv_async_msg(amd, 0.0)) {
        detail::UhdTxAsyncMonitor::Event ev;
        ev.event_code = static_cast<uint32_t>(amd.event_code);
        ev.channel = amd.channel;
        ev.tx_ticks = async_event_ticks(amd, d_cfg_.sample_rate_hz);
        impl.async.push(ev);
    }

    return radio::BurstStatus::Ok;
}

// ---------------------------------------------------------------------------
// collect_result(): blocking RX completion wait
// ---------------------------------------------------------------------------

bool UhdTrxEchoBackend::collect_result(uint64_t schedule_index,
                                       uint64_t wait_ms,
                                       radio::BurstResult& out)
{
    out = radio::BurstResult{};
    out.schedule_index = schedule_index;
    if (!d_impl_ || !d_impl_->rx_stream) {
        out.status = radio::BurstStatus::BackendError;
        out.error = "backend not prepared";
        return true;
    }
    Impl& impl = *d_impl_;

    if (!impl.rx_armed || impl.armed_index != schedule_index) {
        out.status = radio::BurstStatus::BackendError;
        out.error = "collect for a burst whose RX command is not armed";
        return true;
    }

    const int64_t pending_tx_ticks =
        static_cast<int64_t>(impl.pending_tx_ticks);
    const uint64_t tx_sent = impl.pending_tx_sent;
    const uint64_t tx_requested = impl.pending_tx_requested;
    const size_t tx_channels = impl.pending_tx_channels;

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(wait_ms);
    int16_t* cursor = impl.rx_base;
    uint64_t received = 0;
    bool have_first_time = false;
    int64_t rx_time_ticks = -1;
    uint64_t rx_reissues = 0;
    radio::BurstStatus status = radio::BurstStatus::Ok;
    std::string error_note;

    auto finish = [&](radio::BurstStatus st) -> bool {
        // Faulted completions leave the RX stream in a clean state for
        // the next burst (a successful NUM_SAMPS_AND_DONE stream ends by
        // itself; the STOP command is then a harmless no-op).
        if (st != radio::BurstStatus::Ok &&
            st != radio::BurstStatus::PartialHandled)
            abort_rx();
        out.rx_time_ticks = rx_time_ticks;
        out.tx_ticks = pending_tx_ticks;
        out.rx_ticks = impl.armed_rx_ticks;
        out.tx_samples_requested = tx_requested; // per-channel (== L)
        out.tx_samples_sent = tx_sent;           // per-channel
        out.tx_channel_count = tx_channels;
        out.tx_wire_samples_requested = // channels × per-channel
            tx_channels * tx_requested;
        out.tx_wire_samples_sent = tx_channels * tx_sent;
        out.rx_samples_received = received;
        out.rx_reissues = rx_reissues;
        out.status = st;
        out.error = error_note;
        impl.rx_armed = false;
        return true;
    };

    for (;;) {
        if (stop_requested()) {
            abort_rx();
            error_note = "stop while RX recv in flight";
            return finish(radio::BurstStatus::StopDuringIo);
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            error_note = "RX window did not complete within the collect "
                         "wait budget";
            return finish(radio::BurstStatus::Timeout);
        }

        double per_call_s =
            std::chrono::duration<double>(deadline - now).count();
        per_call_s = std::min(per_call_s, d_cfg_.recv_timeout_s);

        const uint64_t remaining_samples = impl.armed_total_samples - received;
        ::uhd::rx_metadata_t md;
        size_t nrecvd = 0;
        try {
            std::vector<void*> buffs{ static_cast<void*>(cursor) };
            nrecvd = impl.rx_stream->recv(buffs, remaining_samples, md,
                                          per_call_s,
                                          /*one_packet=*/false);
        } catch (const std::exception& e) {
            error_note = uhd_error_string("rx_streamer::recv", e);
            return finish(radio::BurstStatus::BackendError);
        }

        // Error codes first: overflow/late/broken-chain VOID the burst
        // (requirement: an overflowed pulse is reported, never delivered
        // to the CIR chain) — even when a partial packet arrived.
        const radio::BurstStatus mapped = map_uhd_rx_error_code(
            static_cast<int32_t>(md.error_code));
        if (mapped != radio::BurstStatus::Ok &&
            mapped != radio::BurstStatus::Timeout) {
            error_note = std::string("rx error: ") + md.strerror();
            return finish(mapped);
        }

        if (nrecvd > 0) {
            if (!have_first_time && md.has_time_spec) {
                // gr-uhd usrp_source: the first packet's time_spec is the
                // device time of the first received sample.
                int64_t first_ticks = 0;
                if (ticks_from_time_parts(md.time_spec.get_full_secs(),
                                          md.time_spec.get_frac_secs(),
                                          d_cfg_.sample_rate_hz,
                                          first_ticks)) {
                    rx_time_ticks = first_ticks;
                    have_first_time = true;
                }
            }
            received += nrecvd;
            cursor += nrecvd * 2;
            if (nrecvd < remaining_samples)
                ++rx_reissues; // partial recv → loop re-issues
            if (received == impl.armed_total_samples) {
                // Window complete.  Attribute async TX events (§5.6): the
                // monitor classifies EVERY event by code (ack/underflow/
                // seq/time) and additionally counts events it cannot tie to
                // this burst as unmatched.  The drain target is a
                // worker-owned FIXED array — no std::vector on the hot
                // path; excess matches are counted as dropped.
                std::array<detail::UhdTxAsyncMonitor::Event, kCollectEvents>
                    events{};
                const size_t n_events = impl.async.drain_for(
                    pending_tx_ticks, events.data(), events.size());
                for (size_t k = 0; k < n_events; ++k) {
                    const auto& ev = events[k];
                    if (ev.event_code == 0 ||
                        ev.event_code == kUhdAsyncBurstAck) {
                        continue;
                    }
                    std::string note;
                    const radio::BurstStatus st =
                        map_uhd_tx_async_event(ev.event_code, note);
                    if (st != radio::BurstStatus::Ok) {
                        if (st == radio::BurstStatus::LateCommand)
                            status = radio::BurstStatus::LateCommand;
                        else if (status == radio::BurstStatus::Ok)
                            status = st;
                        error_note +=
                            error_note.empty() ? note : (", " + note);
                    }
                }
                return finish(status == radio::BurstStatus::Ok &&
                                      rx_reissues > 0
                                  ? radio::BurstStatus::PartialHandled
                                  : status);
            }
            continue;
        }

        // nrecvd == 0 with ERROR_CODE_NONE or ERROR_CODE_TIMEOUT: the
        // command time has not been reached yet (bounded by the
        // deadline above) — keep waiting.
        continue;
    }
}

// ---------------------------------------------------------------------------
// abort_rx / request_stop / device time
// ---------------------------------------------------------------------------

void UhdTrxEchoBackend::abort_rx()
{
    if (!d_impl_ || !d_impl_->rx_stream)
        return;
    try {
        d_impl_->rx_stream->issue_stream_cmd(
            ::uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    } catch (const std::exception&) {
        // Best-effort abort; the next burst arms with a fresh command.
    }
    d_impl_->rx_armed = false;
}

void UhdTrxEchoBackend::request_stop()
{
    d_stop_requested_.store(true, std::memory_order_release);
    if (d_impl_)
        d_impl_->async.stop();
}

bool UhdTrxEchoBackend::stop_requested() const
{
    return d_stop_requested_.load(std::memory_order_acquire);
}

int64_t UhdTrxEchoBackend::device_time_ticks() const
{
    if (!d_impl_ || !d_impl_->session)
        return 0;
    try {
        const ::uhd::time_spec_t t =
            d_impl_->session->device()->get_time_now(0);
        int64_t ticks = 0;
        if (ticks_from_time_parts(t.get_full_secs(), t.get_frac_secs(),
                                  d_cfg_.sample_rate_hz, ticks))
            return ticks;
        return 0;
    } catch (const std::exception&) {
        return 0; // device gone: the worker skips expired grid slots
    }
}

radio::BurstStatus UhdTrxEchoBackend::tune(double freq_hz,
                                           std::string& error)
{
    if (!d_impl_ || !d_impl_->session) {
        error = "backend not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (stop_requested()) {
        error = "backend stopped";
        return radio::BurstStatus::StopDuringIo;
    }
    if (!(freq_hz > 0.0) || !std::isfinite(freq_hz)) {
        error = "tune: freq_hz must be > 0 and finite";
        return radio::BurstStatus::BackendError;
    }
    try {
        // Same multi_usrp device: retune BOTH directions (the RX keeps the
        // deliberate rx_freq_offset_hz), then read back.  The TX leg uses
        // the frozen sense (logical-0) physical channel — identical to the
        // legacy scalar in single-TX, correct when a multi-TX config was
        // built with a divergent scalar.
        Impl& impl = *d_impl_;
        const size_t sense_phys =
            impl.tx_channel_count > 0 ? impl.tx_phys_channels[0]
                                      : d_cfg_.tx_channel;
        double tx = 0.0;
        double rx = 0.0;
        if (!impl.session->tune_tx(freq_hz, sense_phys, 0.0, error, &tx))
            return radio::BurstStatus::BackendError;
        if (!impl.session->tune_rx(freq_hz + d_cfg_.rx_freq_offset_hz,
                                   d_cfg_.rx_channel, 0.0, error, &rx))
            return radio::BurstStatus::BackendError;
        impl.center_freq_hz.store(
            0.5 * (tx + rx - d_cfg_.rx_freq_offset_hz));
    } catch (const std::exception& e) {
        error = uhd_error_string("tune", e);
        return radio::BurstStatus::BackendError;
    }
    return radio::BurstStatus::Ok;
}

double UhdTrxEchoBackend::center_freq_hz() const
{
    return d_impl_ ? d_impl_->center_freq_hz.load() : 0.0;
}

// ---------------------------------------------------------------------------
// Multi-TX (§5.1/§5.2/§5.5/§5.6)
// ---------------------------------------------------------------------------

size_t UhdTrxEchoBackend::tx_channel_count() const
{
    return d_cfg_.tx_channels.empty() ? 1 : d_cfg_.tx_channels.size();
}

radio::BurstStatus UhdTrxEchoBackend::tune_tx_channel(
    size_t logical_channel, double hz, double& actual_hz, std::string& error)
{
    if (!d_impl_ || !d_impl_->session) {
        error = "backend not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (stop_requested()) {
        error = "backend stopped";
        return radio::BurstStatus::StopDuringIo;
    }
    if (!(hz > 0.0) || !std::isfinite(hz)) {
        error = "tune_tx_channel: freq_hz must be > 0 and finite";
        return radio::BurstStatus::BackendError;
    }
    Impl& impl = *d_impl_;
    if (logical_channel >= impl.tx_channel_count) {
        std::ostringstream os;
        os << "tune_tx_channel: logical channel " << logical_channel
           << " out of range (tx_channel_count=" << impl.tx_channel_count
           << ")";
        error = os.str();
        return radio::BurstStatus::BackendError;
    }
    try {
        // Jammer-only: exactly one physical TX channel moves; the sense
        // TX and the RX (plus the co-tuned center_freq_hz_ reference)
        // are untouched.  Burst-boundary serialization is the caller's
        // contract (EchoTimer M5); this never runs concurrently with
        // issue_*/collect_result.
        const size_t phys = impl.tx_phys_channels[logical_channel];
        // A retune that does not actually land on the requested frequency
        // must NOT be recorded as the new jammer frequency (§5.5): fail
        // explicitly so the worker keeps the previous value and retries.
        if (!impl.session->tune_tx(hz, phys, kUhdTxFreqReadbackTolHz, error,
                                   &actual_hz)) {
            return radio::BurstStatus::BackendError;
        }
        impl.tx_actual_freq_hz[logical_channel] = actual_hz;
    } catch (const std::exception& e) {
        error = uhd_error_string("tune_tx_channel", e);
        return radio::BurstStatus::BackendError;
    }
    return radio::BurstStatus::Ok;
}

radio::TxAsyncCounts UhdTrxEchoBackend::tx_async_counts() const
{
    if (!d_impl_)
        return radio::TxAsyncCounts{};
    return d_impl_->async.counts();
}

RadioDeviceCapabilities UhdTrxEchoBackend::capabilities() const
{
    return d_caps_;
}

} // namespace radio
} // namespace openuwb
