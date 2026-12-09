// SPDX-License-Identifier: GPL-3.0-or-later
// uhd_config.h implementation (Stage B3: moved out of the public header).

#include "openuwb/radio/uhd_config.h"

#include <iomanip>
#include <sstream>

namespace openuwb {
namespace radio {

radio::BurstStatus map_uhd_rx_error_code(int32_t code) {
    switch (code) {
    case kUhdRxErrorNone:
        return radio::BurstStatus::Ok;
    case kUhdRxErrorTimeout:
        return radio::BurstStatus::Timeout;
    case kUhdRxErrorOverflow:
        return radio::BurstStatus::Overflow;
    case kUhdRxErrorLateCommand:
        return radio::BurstStatus::LateCommand;
    case kUhdRxErrorBrokenChain:
        return radio::BurstStatus::BrokenChain;
    default:
        // alignment / bad_packet / anything unknown: transport-level
        // failure needing intervention.
        return radio::BurstStatus::BackendError;
    }
}

radio::BurstStatus map_uhd_tx_async_event(uint32_t event_code,
                                                std::string& note) {
    if (event_code == 0 || event_code == kUhdAsyncBurstAck)
        return radio::BurstStatus::Ok;

    radio::BurstStatus worst = radio::BurstStatus::Ok;
    auto bump = [&](radio::BurstStatus s, const char* what) {
        note += note.empty() ? what : std::string(", ") + what;
        // Severity: LateCommand beats transport errors; any event keeps
        // the burst non-ok.
        if (s == radio::BurstStatus::LateCommand)
            worst = s;
        else if (worst == radio::BurstStatus::Ok)
            worst = s;
    };
    if (event_code & kUhdAsyncTimeError)
        bump(radio::BurstStatus::LateCommand, "tx_time_error");
    if (event_code & (kUhdAsyncUnderflow | kUhdAsyncUnderflowInPacket))
        bump(radio::BurstStatus::BackendError, "tx_underflow");
    if (event_code & (kUhdAsyncSeqError | kUhdAsyncSeqErrorInBurst))
        bump(radio::BurstStatus::BackendError, "tx_seq_error");
    // USER_PAYLOAD (0x40) is informational; unknown bits above it are
    // surfaced rather than silently dropped.
    if (event_code & ~uint32_t(0x7F))
        bump(radio::BurstStatus::BackendError, "tx_unknown_event");
    return worst;
}

std::string make_device_unavailable_error(const std::string& what) {
    return "device unavailable: " + what;
}

bool validate_fragment_flags(const radio::BurstFragment* frags,
                                    size_t count,
                                    std::string* error) {
    auto fail = [&](const char* what) {
        if (error)
            *error = what;
        return false;
    };
    if (frags == nullptr || count == 0 ||
        count > support::kBurstMaxFragmentsPerBurst)
        return fail("empty or oversized fragment list");
    for (size_t i = 0; i < count; ++i) {
        const unsigned f = frags[i].flags;
        if (frags[i].count == 0)
            return fail("fragment with zero samples");
        if (i == 0) {
            if (!(f & radio::kFlagTimeSpec) || !(f & radio::kFlagStartOfBurst))
                return fail("first fragment lacks time spec + SOB");
        } else if (f & (radio::kFlagTimeSpec | radio::kFlagStartOfBurst)) {
            return fail("SOB / time spec outside the first fragment");
        }
        if (i + 1 == count) {
            if (!(f & radio::kFlagEndOfBurst))
                return fail("last fragment lacks EOB");
        } else if (f & radio::kFlagEndOfBurst) {
            return fail("EOB outside the last fragment");
        }
    }
    return true;
}

bool time_parts_from_ticks(int64_t ticks, double rate_hz,
                                  int64_t& full, double& frac) {
    if (!(rate_hz > 0.0) || ticks < 0)
        return false;
    const double secs = static_cast<double>(ticks) / rate_hz;
    if (!(secs < 9.0e18))
        return false; // full seconds would not fit int64
    full = static_cast<int64_t>(std::floor(secs));
    double rem_ticks = static_cast<double>(ticks) -
                       static_cast<double>(full) * rate_hz;
    if (rem_ticks < 0.0)
        rem_ticks = 0.0;
    if (rem_ticks >= rate_hz)
        rem_ticks = rate_hz - 1.0; // clamp double rounding into [0, rate)
    frac = rem_ticks / rate_hz;
    return true;
}

bool ticks_from_time_parts(int64_t full, double frac, double rate_hz,
                                  int64_t& ticks) {
    if (!(rate_hz > 0.0) || full < 0)
        return false;
    if (!(frac >= 0.0 && frac < 1.0))
        return false;
    const double whole_d = std::floor(static_cast<double>(full) * rate_hz);
    if (!(whole_d <= 9.0e18))
        return false;
    const int64_t whole = static_cast<int64_t>(whole_d);
    const int64_t frac_ticks = static_cast<int64_t>(
        std::llround(frac * rate_hz));
    return support::checked_i64_add(whole, frac_ticks, ticks);
}

std::vector<UhdTxChannelConfig>
effective_tx_channels(const UhdBurstBackendConfig& cfg) {
    if (!cfg.tx_channels.empty())
        return cfg.tx_channels;
    UhdTxChannelConfig single;
    single.channel = cfg.tx_channel;
    single.antenna = cfg.tx_antenna;
    single.gain_db = cfg.tx_gain_db;
    single.center_freq_hz = cfg.center_freq_hz;
    return std::vector<UhdTxChannelConfig>{ single };
}

bool validate_tx_channels(
    const std::vector<UhdTxChannelConfig>& channels,
    std::string* error) {
    auto fail = [&](const char* what) {
        if (error)
            *error = what;
        return false;
    };
    if (channels.empty() ||
        channels.size() > radio::kEchoMaxTxChannels)
        return fail("tx_channels must hold 1..kEchoMaxTxChannels entries");
    for (size_t i = 0; i < channels.size(); ++i) {
        const auto& c = channels[i];
        if (c.channel >= radio::kEchoMaxTxChannels)
            return fail("tx channel index out of range");
        for (size_t j = 0; j < i; ++j)
            if (channels[j].channel == c.channel)
                return fail("tx physical channels must be unique");
        if (!std::isfinite(c.center_freq_hz) || c.center_freq_hz < 0.0)
            return fail("tx center_freq_hz must be >= 0 and finite");
        if (!std::isfinite(c.gain_db))
            return fail("tx gain_db must be finite (negative = not set)");
        if (c.gain_db >= 0.0 && c.gain_db > 120.0)
            return fail("tx gain_db must be <= 120 when set");
    }
    return true;
}

bool validate_uhd_burst_backend_config(
    const UhdBurstBackendConfig& cfg, std::string* error) {
    auto fail = [&](const char* what) {
        if (error)
            *error = what;
        return false;
    };
    if (!(cfg.sample_rate_hz > 0.0) || !std::isfinite(cfg.sample_rate_hz))
        return fail("sample_rate_hz must be > 0 and finite");
    if (!(cfg.rate_tolerance_rel > 0.0) ||
        !(cfg.rate_tolerance_rel < 1e-3) ||
        !std::isfinite(cfg.rate_tolerance_rel))
        return fail("rate_tolerance_rel must be in (0, 1e-3)");
    if (!(cfg.send_timeout_s > 0.0) || !(cfg.send_timeout_s <= 10.0) ||
        !std::isfinite(cfg.send_timeout_s))
        return fail("send_timeout_s must be in (0, 10]");
    if (!(cfg.recv_timeout_s > 0.0) || !(cfg.recv_timeout_s <= 10.0) ||
        !std::isfinite(cfg.recv_timeout_s))
        return fail("recv_timeout_s must be in (0, 10]");
    if (!std::isfinite(cfg.center_freq_hz) || cfg.center_freq_hz < 0.0)
        return fail("center_freq_hz must be >= 0 and finite");
    if (!std::isfinite(cfg.rx_freq_offset_hz) ||
        std::fabs(cfg.rx_freq_offset_hz) > 1.0e6)
        return fail("rx_freq_offset_hz must be finite and |offset| <= 1e6");
    if (!std::isfinite(cfg.tx_gain_db))
        return fail("tx_gain_db must be finite (negative = not set)");
    if (!std::isfinite(cfg.rx_gain_db))
        return fail("rx_gain_db must be finite (negative = not set)");
    if (cfg.tx_gain_db >= 0.0 && cfg.tx_gain_db > 120.0)
        return fail("tx_gain_db must be <= 120 when set");
    if (cfg.rx_gain_db >= 0.0 && cfg.rx_gain_db > 120.0)
        return fail("rx_gain_db must be <= 120 when set");
    // Multi-TX entries validated only when present; empty keeps the
    // legacy scalar path bit-exact (no new failure modes).
    if (!cfg.tx_channels.empty() &&
        !validate_tx_channels(cfg.tx_channels, error))
        return false;
    if (!std::isfinite(cfg.master_clock_rate_hz) ||
        cfg.master_clock_rate_hz < 0.0)
        return fail("master_clock_rate_hz must be finite and >= 0");
    {
        std::string transport_err;
        if (!validate_radio_transport_tuning(cfg.transport, &transport_err)) {
            if (error)
                *error = transport_err;
            return false;
        }
    }
    return true;
}

bool build_uhd_dry_run_plan(const UhdBurstBackendConfig& cfg,
                                   const support::BurstSchedulePrepared& grid,
                                   int64_t t0_ticks,
                                   uint64_t schedule_index,
                                   uint64_t tx_samples,
                                   uint64_t rx_samples,
                                   UhdDryRunPlan& plan,
                                   std::string* error) {
    auto fail = [&](const char* what) {
        if (error)
            *error = what;
        return false;
    };
    plan = UhdDryRunPlan{};
    if (!validate_uhd_burst_backend_config(cfg, error))
        return false;

    // Burst geometry: lengths positive and fragmentable by the shared
    // planner (fixed fragment arrays — the same limit the live path has).
    if (tx_samples == 0 || rx_samples == 0)
        return fail("tx_samples and rx_samples must be > 0");
    support::BurstFragmentSpan spans[support::kBurstMaxFragmentsPerBurst];
    size_t ntx = 0;
    size_t nrx = 0;
    if (!support::plan_burst_fragments(tx_samples, grid.max_fragment_size, spans,
                              support::kBurstMaxFragmentsPerBurst, ntx) ||
        !support::plan_burst_fragments(rx_samples, grid.max_fragment_size, spans,
                              support::kBurstMaxFragmentsPerBurst, nrx))
        return fail("burst geometry needs too many fragments");

    int64_t rx_ticks = 0;
    if (!support::checked_i64_sub(t0_ticks, grid.pre_guard_ticks, rx_ticks) ||
        rx_ticks < 0)
        return fail("t0_ticks must leave room for pre_guard (rx_ticks >= 0)");

    // Echo configuration.
    plan.device_args = cfg.device_args;
    plan.sample_rate_hz = cfg.sample_rate_hz;
    plan.rate_tolerance_rel = cfg.rate_tolerance_rel;
    plan.tx_channel = cfg.tx_channel;
    plan.rx_channel = cfg.rx_channel;
    plan.clock_source = cfg.clock_source;
    plan.time_source = cfg.time_source;
    plan.tx_antenna = cfg.tx_antenna;
    plan.rx_antenna = cfg.rx_antenna;
    plan.center_freq_hz = cfg.center_freq_hz;
    plan.rx_freq_offset_hz = cfg.rx_freq_offset_hz;
    plan.tx_gain_db = cfg.tx_gain_db;
    plan.rx_gain_db = cfg.rx_gain_db;
    plan.send_timeout_s = cfg.send_timeout_s;
    plan.recv_timeout_s = cfg.recv_timeout_s;

    // Scheduler contract + geometry.
    plan.pri_num = grid.pri_num;
    plan.pri_den = grid.pri_den;
    plan.pre_guard_ticks = grid.pre_guard_ticks;
    plan.max_fragment_size = grid.max_fragment_size;
    plan.schedule_index = schedule_index;
    plan.t0_ticks = t0_ticks;
    plan.tx_samples = tx_samples;
    plan.rx_samples = rx_samples;
    plan.tx_ticks = t0_ticks;
    plan.rx_ticks = rx_ticks;

    // Derived display values (double precision, display only — all
    // scheduling stays in exact integer tick space).
    plan.pri_s = static_cast<double>(grid.pri_num) /
                 (static_cast<double>(grid.pri_den) * cfg.sample_rate_hz);
    plan.pre_guard_s = static_cast<double>(grid.pre_guard_ticks) /
                       cfg.sample_rate_hz;
    plan.tx_window_us = static_cast<double>(tx_samples) /
                        cfg.sample_rate_hz * 1e6;
    plan.rx_window_us = static_cast<double>(rx_samples) /
                        cfg.sample_rate_hz * 1e6;
    plan.tx_bytes = tx_samples * 4;
    plan.rx_bytes = rx_samples * 4;
    plan.tx_fragments = static_cast<uint64_t>(ntx);
    plan.rx_fragments = static_cast<uint64_t>(nrx);
    // Multi-TX reserve (M1): effective channels without touching print.
    {
        const auto eff = effective_tx_channels(cfg);
        plan.tx_channel_count = eff.size();
        plan.tx_physical_channels.clear();
        for (const auto& c : eff)
            plan.tx_physical_channels.push_back(c.channel);
        plan.tx_wire_bytes = plan.tx_bytes * static_cast<uint64_t>(eff.size());
    }
    return true;
}

std::string print_uhd_dry_run_plan(const UhdDryRunPlan& p) {
    // Full-precision doubles (exact rate line; no silent rounding of the
    // printed contract).
    auto d = [](double v) {
        std::ostringstream s;
        s << std::setprecision(17) << v;
        return s.str();
    };
    std::ostringstream os;
    os << "uwb_uhd_burst_backend DRY-RUN (no device opened)\n";
    os << "[device]\n";
    os << "device_args              = " << p.device_args << "\n";
    os << "clock_source             = "
       << (p.clock_source.empty() ? "(untouched)" : p.clock_source) << "\n";
    os << "time_source              = "
       << (p.time_source.empty() ? "(untouched)" : p.time_source) << "\n";
    os << "tx_channel               = " << p.tx_channel << "\n";
    os << "rx_channel               = " << p.rx_channel << "\n";
    os << "tx_antenna               = "
       << (p.tx_antenna.empty() ? "(untouched)" : p.tx_antenna) << "\n";
    os << "rx_antenna               = "
       << (p.rx_antenna.empty() ? "(untouched)" : p.rx_antenna) << "\n";
    os << "center_freq_hz           = "
       << (p.center_freq_hz > 0.0 ? d(p.center_freq_hz)
                                  : std::string("(untouched)"))
       << "\n";
    os << "rx_freq_offset_hz        = " << d(p.rx_freq_offset_hz)
       << (p.rx_freq_offset_hz == 0.0 ? " (TX/RX co-tuned)" : " (RX-only tune offset)")
       << "\n";
    os << "tx_gain_db               = "
       << (p.tx_gain_db >= 0.0 ? d(p.tx_gain_db)
                               : std::string("(untouched)"))
       << "\n";
    os << "rx_gain_db               = "
       << (p.rx_gain_db >= 0.0 ? d(p.rx_gain_db)
                               : std::string("(untouched)"))
       << "\n";
    os << "[streamers]\n";
    os << "otw_format               = sc16\n";
    os << "cpu_format               = s16\n";
    os << "sample_rate_hz           = " << d(p.sample_rate_hz) << "\n";
    os << "rate_readback            = strict rel_tol=" << d(p.rate_tolerance_rel)
       << " (silent coercion rejected)\n";
    os << "[scheduler contract]\n";
    os << "pri_ticks                = " << p.pri_num << "/" << p.pri_den
       << "\n";
    os << "pri_s                    = " << d(p.pri_s) << "\n";
    os << "pre_guard_ticks          = " << p.pre_guard_ticks << " ("
       << d(p.pre_guard_s) << " s)\n";
    os << "[burst geometry]\n";
    os << "schedule_index           = " << p.schedule_index << "\n";
    os << "t0_ticks                 = " << p.t0_ticks << "\n";
    os << "tx_ticks / rx_ticks      = " << p.tx_ticks << " / "
       << p.rx_ticks << " (rx BEFORE tx)\n";
    os << "tx_samples / rx_samples  = " << p.tx_samples << " / "
       << p.rx_samples << "\n";
    os << "tx_window_us / rx_window_us = " << d(p.tx_window_us) << " / "
       << d(p.rx_window_us) << "\n";
    os << "tx_fragments / rx_fragments = " << p.tx_fragments << " / "
       << p.rx_fragments << " (max_fragment_size=" << p.max_fragment_size
       << ")\n";
    os << "tx_bytes / rx_bytes      = " << p.tx_bytes << " / "
       << p.rx_bytes << " (sc16 = 4 B/sample)\n";
    os << "[io contract]\n";
    os << "command_order            = issue_rx(NUM_SAMPS_AND_DONE, "
          "timed) BEFORE issue_tx(send loop)\n";
    os << "tx_metadata              = SOB+time_spec on first send call; "
          "EOB on a dedicated zero-length call after all data\n";
    os << "rx_stream_mode           = NUM_SAMPS_AND_DONE, stream_now=false, "
          "time_spec=rx_ticks\n";
    os << "rx_error_map             = 0x0:none 0x1:timeout 0x2:late_command "
          "0x4:broken_chain 0x8:overflow else:backend_error\n";
    os << "tx_async_map             = time_error:late_command "
          "underflow/seq_error:backend_error burst_ack:normal\n";
    os << "send/recv_timeout_s      = " << d(p.send_timeout_s) << " / "
       << d(p.recv_timeout_s) << " (per call; partial re-issued)\n";
    os << "stop_safety              = request_stop wakes collect_result; "
          "abort_rx issues STOP_CONTINUOUS\n";
    os << "dry-run complete: no device was opened\n";
    return os.str();
}

} // namespace radio
} // namespace openuwb
