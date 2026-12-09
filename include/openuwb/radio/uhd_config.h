/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UhdTrxEchoBackend configuration, contract mapping and dry-run planning
 * (Radar Step 11) — UHD-FREE header.
 *
 * This header deliberately does NOT include any UHD header so that the
 * full contract surface of the real backend — configuration validation,
 * the UHD error-code → BurstStatus mappings, device-time tick conversions
 * and the no-device dry-run plan — is compiled and QA-ed on machines
 * without UHD.  The UHD-dependent implementation lives in
 * uwb_uhd_burst_backend.{h,cc} and is built only when CMake finds UHD
 * (ENABLE_UHD_BACKEND); that TU cross-checks the ABI constants below with
 * static_assert against the real UHD enums.
 *
 * UHD error/event ABI: rx_metadata_t::error_code and
 * async_metadata_t::event_code are part of the UHD ABI and have been
 * stable since UHD 3.x (values below); gr-uhd maps the same named
 * constants (gr-uhd/lib/usrp_source_impl.cc ERROR_CODE_* handling,
 * usrp_sink_impl.cc async_event_loop EVENT_CODE_* bit tests).
 */

#pragma once
// Self-containment regression guard (same pattern as qa_uwb_echo_timer):
// this shared header must pull in its own size_t.
#include <openuwb/support/api.h>
#include <openuwb/support/checked_math.h>
#include <openuwb/support/sample_rate.h>
#include <openuwb/radio/trx_echo_backend.h>
#include <openuwb/radio/radio_device_config.h>
#include <openuwb/support/burst_schedule_grid.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {

// ---------------------------------------------------------------------------
// UHD ABI constants (integer values; cross-checked with static_assert in
// the UHD-linked TU).
// ---------------------------------------------------------------------------

// ::uhd::rx_metadata_t::error_code_t (REAL UHD 4.1 ABI — NOT contiguous:
// late=0x2, broken_chain=0x4, overflow=0x8, alignment=0xc, bad_packet=0xf;
// cross-checked with static_assert in the UHD-linked TU).
inline constexpr int32_t kUhdRxErrorNone = 0x0;
inline constexpr int32_t kUhdRxErrorTimeout = 0x1;
inline constexpr int32_t kUhdRxErrorLateCommand = 0x2;
inline constexpr int32_t kUhdRxErrorBrokenChain = 0x4;
inline constexpr int32_t kUhdRxErrorOverflow = 0x8;
inline constexpr int32_t kUhdRxErrorAlignment = 0xc;
inline constexpr int32_t kUhdRxErrorBadPacket = 0xf;

// ::uhd::async_metadata_t::event_code_t (bitmask; USER_PAYLOAD = 0x40 is
// informational, not an error).
inline constexpr uint32_t kUhdAsyncBurstAck = 0x1;
inline constexpr uint32_t kUhdAsyncUnderflow = 0x2;
inline constexpr uint32_t kUhdAsyncSeqError = 0x4;
inline constexpr uint32_t kUhdAsyncTimeError = 0x8;
inline constexpr uint32_t kUhdAsyncUnderflowInPacket = 0x10;
inline constexpr uint32_t kUhdAsyncSeqErrorInBurst = 0x20;
inline constexpr uint32_t kUhdAsyncUserPayload = 0x40;

// Map one UHD RX stream error code (rx_metadata_t::error_code as int) to
// the backend BurstStatus the EchoTimer worker understands.  ERROR_CODE_NONE
// is not an error: it returns Ok (the caller continues its recv loop).
UWB_API radio::BurstStatus map_uhd_rx_error_code(int32_t code);

// Map one drained TX async metadata event (async_metadata_t::event_code,
// bitmask) to a BurstStatus.  Multiple bits can be set in one event; the
// most severe mapping wins.  BURST_ACK / no bits are normal (Ok); any
// non-ack event is appended to `note` for the per-burst uhd_error string.
UWB_API radio::BurstStatus map_uhd_tx_async_event(uint32_t event_code,
                                                std::string& note);

// The prepare()-failure message for a missing/misconfigured device.  The
// exact prefix is a contract: it is how the operator (and QA) distinguish
// "no USRP present / unreachable" from any other backend failure, and the
// block surfaces it verbatim in the backend_prepare_failed status event.
UWB_API std::string make_device_unavailable_error(const std::string& what);

// ---------------------------------------------------------------------------
// Planned-burst fragment flag contract (shared by the UhdTrxEchoBackend; the
// FakeTrxEchoBackend keeps its own private copy of the same rules)
// ---------------------------------------------------------------------------

// The FIRST fragment of a burst carries kFlagTimeSpec + kFlagStartOfBurst,
// the LAST fragment carries kFlagEndOfBurst, intermediates carry neither,
// and every fragment is non-empty.  Violations are broken chains.
UWB_API bool validate_fragment_flags(const radio::BurstFragment* frags,
                                    size_t count,
                                    std::string* error = nullptr);

// ---------------------------------------------------------------------------
// Strict sample-rate readback policy
// ---------------------------------------------------------------------------

// Strict sample-rate read-back: the radio layer accepts any finite positive
// requested rate (the DSP/PHY/runtime resampler whitelist owns the supported
// native set), and a hardware read-back difference beyond the tolerance is a
// hard prepare() failure so silent UHD coercion is never accepted.  The
// shared read-back vocabulary lives in <openuwb/support/sample_rate.h>.
inline constexpr double kUhdTxFreqReadbackTolHz = 100.0;

// ---------------------------------------------------------------------------
// Device-time tick <-> (full, frac) conversions
// ---------------------------------------------------------------------------

// Device ticks → UHD time parts: full = floor(ticks / rate),
// frac in [0, 1) with full double precision on the fraction (sub-tick
// error ~1e-16 s at 737.28 MS/s).  Deterministic round trip with
// ticks_from_time_parts.
UWB_API bool time_parts_from_ticks(int64_t ticks, double rate_hz,
                                  int64_t& full, double& frac);

// UHD time parts → device ticks: llround(full * rate) + llround(frac * rate),
// checked against the int64 range (documented accuracy: ±~64 ticks at
// GPS-scale full seconds because of double spacing; irrelevant for the
// PRI grid — the geometry itself stays in exact integer tick space).
UWB_API bool ticks_from_time_parts(int64_t full, double frac, double rate_hz,
                                  int64_t& ticks);

// ---------------------------------------------------------------------------
// Backend configuration (validated once by validate_uhd_burst_backend_config;
// the UHD-linked implementation re-freezes it in prepare())
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Multi-TX channel configuration (§5.1).  At most kEchoMaxTxChannels TX
// channels; config stage may allocate, hot path never touches this.
// ---------------------------------------------------------------------------

struct UhdTxChannelConfig {
    size_t channel = 0; // physical TX channel inside the multi_usrp device
    std::string antenna; // empty = leave untouched
    double gain_db = -1.0; // negative = leave untouched (0 dB is explicit)
    double center_freq_hz = 0.0; // 0 = leave untouched
};

struct UhdBurstBackendConfig {
    // Device args for multi_usrp::make (e.g. "addr=192.168.10.2");
    // empty = UHD default discovery.
    std::string device_args;
    // Required radio rate for BOTH directions, read back strictly.
    double sample_rate_hz = support::kNativeRate737p28MHz;
    double rate_tolerance_rel = support::kUhdReadbackRateRelTol;
    // Channels inside the SAME multi_usrp device (SC16 streamers).
    size_t tx_channel = 0;
    size_t rx_channel = 1;
    // Multi-TX (§5.1): empty = legacy single-TX scalar above.  Non-empty =
    // 1..kEchoMaxTxChannels entries used verbatim (scalars ignored).
    std::vector<UhdTxChannelConfig> tx_channels;
    // Optional clock/time source ("internal" for single-device radar).
    // Empty = leave the device configuration untouched.
    std::string clock_source;
    std::string time_source;
    // Optional antennas ("TX/RX", "RX2", ...); empty = leave untouched.
    std::string tx_antenna;
    std::string rx_antenna;
    // Optional center frequency; 0 = leave untouched.  TX is tuned here.
    double center_freq_hz = 0.0;
    // Deliberate RX-only tune offset (Hz): the RX LO is programmed to
    // center_freq_hz + rx_freq_offset_hz.  The X410 synthesizes TX and RX on
    // independent LO2 + RFDC-NCO paths but they share the reference: the
    // measured per-repetition phase drift with both co-tuned is ~5e-4
    // rad/rep, i.e. there is NO TX-RX CFO to cancel and the CIR repetition
    // average is already coherent.  A NONZERO value INJECTS a real CFO
    // (verified: -23900 Hz -> -23.8 kHz baseband, the coherent gain collapses
    // and the CIR metric drops ~13x), so it is a diagnostic/compensation
    // knob, not a fix.  0 = TX and RX both at center_freq_hz.
    double rx_freq_offset_hz = 0.0;
    // Optional gains; NEGATIVE = leave untouched (an explicit 0 dB is a
    // real setting and must not collide with the sentinel).
    double tx_gain_db = -1.0;
    double rx_gain_db = -1.0;
    // Per-call UHD buffer timeouts (seconds): send() waits for device
    // buffer space, recv() waits for one packet; burst-level bounds are
    // the EchoTimer's rx_collect_wait_ms.
    double send_timeout_s = 0.1;
    double recv_timeout_s = 0.1;

    // Optional multi-device / multi-rate controls (safe defaults keep the
    // historical native-rate behaviour bit-exact when left at 0/false).
    RadioDeviceModel device_model = RadioDeviceModel::AutoDetect;
    double master_clock_rate_hz = 0.0; // 0 = device default
    bool allow_rate_coercion = false;  // false = strict read-back, fail closed
    RadioTransportTuning transport;
};

// Compat conversion: legacy scalars → one entry; non-empty tx_channels
// used verbatim.  Config stage only (may allocate).
UWB_API std::vector<UhdTxChannelConfig>
effective_tx_channels(const UhdBurstBackendConfig& cfg);

// Per-channel entries: 1..kEchoMaxTxChannels, physical channels unique
// and < kEchoMaxTxChannels, frequency/gain finite (negative gain and
// zero frequency are the "leave untouched" sentinels).
UWB_API bool validate_tx_channels(
    const std::vector<UhdTxChannelConfig>& channels,
    std::string* error = nullptr);

UWB_API bool validate_uhd_burst_backend_config(
    const UhdBurstBackendConfig& cfg, std::string* error = nullptr);

// ---------------------------------------------------------------------------
// Dry-run plan (no device: pure contract, printable and QA-able)
// ---------------------------------------------------------------------------

struct UhdDryRunPlan {
    // Echoed configuration.
    std::string device_args;
    double sample_rate_hz = 0.0;
    double rate_tolerance_rel = 0.0;
    size_t tx_channel = 0;
    size_t rx_channel = 0;
    std::string clock_source;
    std::string time_source;
    std::string tx_antenna;
    std::string rx_antenna;
    double center_freq_hz = 0.0;
    double rx_freq_offset_hz = 0.0;
    double tx_gain_db = 0.0;
    double rx_gain_db = 0.0;
    double send_timeout_s = 0.0;
    double recv_timeout_s = 0.0;

    // Frozen scheduler contract.
    int64_t pri_num = 0;
    int64_t pri_den = 0;
    int64_t pre_guard_ticks = 0;
    uint64_t max_fragment_size = 0;

    // Burst geometry (first grid slot of the planned schedule).
    uint64_t schedule_index = 0;
    int64_t t0_ticks = 0;
    uint64_t tx_samples = 0;
    uint64_t rx_samples = 0;
    int64_t tx_ticks = 0; // = t0_ticks
    int64_t rx_ticks = 0; // = t0_ticks - pre_guard (BEFORE tx)

    // Multi-TX reserve (§5.1/5.2, M1): populated by the builder, print
    // format frozen until M2.
    size_t tx_channel_count = 1;
    std::vector<size_t> tx_physical_channels;
    uint64_t tx_wire_bytes = 0; // channels x per-channel (transport total)

    // Derived display values.
    double pri_s = 0.0;
    double pre_guard_s = 0.0;
    double tx_window_us = 0.0;
    double rx_window_us = 0.0;
    uint64_t tx_bytes = 0; // SC16: 4 bytes per sample pair
    uint64_t rx_bytes = 0;
    uint64_t tx_fragments = 0;
    uint64_t rx_fragments = 0;
};

// Build the dry-run plan from a validated config + prepared grid + burst
// geometry.  Pure integer/derived math on the SAME core the real backend
// is driven by (support::plan_burst_fragments), so the printed contract is the
// executed contract.  Fails on invalid config/geometry.
UWB_API bool build_uhd_dry_run_plan(const UhdBurstBackendConfig& cfg,
                                   const support::BurstSchedulePrepared& grid,
                                   int64_t t0_ticks,
                                   uint64_t schedule_index,
                                   uint64_t tx_samples,
                                   uint64_t rx_samples,
                                   UhdDryRunPlan& plan,
                                   std::string* error = nullptr);

UWB_API std::string print_uhd_dry_run_plan(const UhdDryRunPlan& p);

} // namespace radio
} // namespace openuwb

