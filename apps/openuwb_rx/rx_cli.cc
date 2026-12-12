/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * CLI parsing and fail-closed validation for uwb_dw3000_live.
 */
#include "rx_cli.h"

#include "../common/cli_parse.h"

#include <cmath>
#include <stdexcept>
#include <string>

#include <openuwb/runtime/rx/scan_gate.h>
#include <openuwb/support/log.h>

namespace openuwb {
namespace apps {

namespace {

// Map the operator-facing DW1000 name to the demod/mod SFD table name.  All
// accepted values are 8-symbol SFDs, which is what the Ipatov pulse cache and
// the DW1000 default assume.
const char* normalize_sic_sfd(const std::string& s)
{
    if (s == "dw-8" || s == "dw8" || s == "decawave")
        return "decawave";
    if (s == "4z1") return "4z1";
    if (s == "4z2") return "4z2";
    if (s == "4z3") return "4z3";
    if (s == "4z4") return "4z4";
    if (s == "ieee") return "ieee";
    return nullptr;
}

bool sic_ipatov_reps(size_t reps)
{
    return reps == 64 || reps == 128 || reps == 256;
}

} // namespace

LiveRxCli parse_live_rx_cli(int argc, char** argv)
{
    LiveRxCli cli;
    bool mode_explicit = false, sync_explicit = false;
    bool lead_explicit = false, alignment_explicit = false;
    LiveRxConfig& o = cli.config;
    for (int i=1; i<argc; ++i) {
        const std::string key=argv[i];
        mode_explicit |= key == "--mode";
        sync_explicit |= key == "--sync";
        lead_explicit |= key == "--timed-lead-us";
        alignment_explicit |= key == "--timed-alignment";
        if (key=="--interference" || key=="--autocorr-when-locked") o.explicit_scan = true;
        auto value=[&] { if (++i>=argc) throw std::runtime_error("missing value for "+key); return std::string(argv[i]); };
        if (key=="--help") { cli.help = true; return cli; }
        else if (key=="--args") o.args=value();
        else if (key=="--channel") { o.channel=value(); o.channel_explicit = true; }
        else if (key=="--antenna") o.antenna=value();
        else if (key=="--subdev") o.subdev=value();
        else if (key=="--freq") o.freq=cli_require_double(key, value().c_str());
        else if (key=="--gain") { o.gain=cli_require_double(key, value().c_str()); o.gain_explicit = true; }
        else if (key=="--seconds") o.seconds=cli_require_double(key, value().c_str());
        else if (key=="--workers") o.workers=cli_require_size(key, value().c_str());
        else if (key=="--queue") o.capacity=cli_require_size(key, value().c_str());
        else if (key=="--rx-trace") o.rx_trace=value();
        else if (key=="--ring-lease") o.ring_lease=value();
        else if (key=="--ring-protect-timeout-us") o.ring_protect_timeout_us=cli_require_size(key, value().c_str());
        else if (key=="--sync-replay") o.sync_replay=true;
        else if (key=="--acq-snapshot-ms") o.acq_snapshot_ms=cli_require_double(key, value().c_str());
        else if (key=="--timed-live-uhd") o.timed_live_uhd=true;
        else if (key=="--timed-acquire-burst-ms") o.timed_acquire_burst_ms=cli_require_double(key, value().c_str());
        else if (key=="--raw-blocks") o.raw_blocks=cli_require_size(key, value().c_str());
        else if (key=="--rx-diagnostics") o.rx_diagnostics = true;
        else if (key=="--summary") o.summary=cli_require_size(key, value().c_str());
        else if (key=="--cir") o.cir=value();
        else if (key=="--adaptive-cir-taps") {
            const auto mode = value();
            if (mode != "on" && mode != "off")
                throw std::runtime_error("--adaptive-cir-taps must be on or off");
            o.adaptive_cir_taps = mode == "on";
        }
        else if (key=="--taps") o.taps=value();
        else if (key=="--print") o.print=value();
        else if (key=="--replay") o.replay=value();
        else if (key=="--native-rate")
            o.native_rate_hz = cli_require_double(key, value().c_str());
        else if (key=="--mcr")
            o.master_clock_rate_hz = cli_require_double(key, value().c_str());
        else if (key=="--recv-frame-size")
            o.recv_frame_size = cli_require_size(key, value().c_str());
        else if (key=="--num-recv-frames")
            o.num_recv_frames = cli_require_size(key, value().c_str());
        else if (key=="--mode") o.mode=value();
        else if (key=="--sync") o.sync=value();
        else if (key=="--period-ms") o.period_ms=cli_require_double(key, value().c_str());
        else if (key=="--post-guard") o.post_guard=cli_require_size(key, value().c_str());
        else if (key=="--locked-pre-guard") o.locked_pre_guard=cli_require_size(key, value().c_str());
        else if (key=="--locked-roi") o.locked_roi=cli_require_size(key, value().c_str());
        else if (key=="--lock-fcs") o.lock_fcs=value();
        else if (key=="--stop-after-sfd") o.stop_after_sfd=value();
        else if (key=="--stop-after-cir") o.stop_after_cir=value();
        else if (key=="--lock-observations") o.lock_observations=cli_require_size(key, value().c_str());
        else if (key=="--holdover") o.holdover=cli_require_size(key, value().c_str());
        else if (key=="--reacquire") o.reacquire=cli_require_size(key, value().c_str());
        else if (key=="--lock-residual-limit") o.lock_residual_limit=cli_require_double(key, value().c_str());
        else if (key=="--interference") o.interference=(value()!="off");
        else if (key=="--tone") { o.tone=(value()!="off"); o.tone_explicit = true; }
        else if (key=="--tone-period-ms") o.tone_period_ms=cli_require_double(key, value().c_str());
        else if (key=="--tone-training-ms") o.tone_training_ms=cli_require_double(key, value().c_str());
        else if (key=="--fused") o.fused=(value()!="off");
        else if (key=="--ondemand") o.ondemand=value();
        else if (key=="--cfo-refit") o.cfo_refit=value();
        else if (key=="--cfo-refit-skip-rad") o.cfo_refit_skip_rad=cli_require_double(key, value().c_str());
        else if (key=="--cfo-refit-min-peaks") o.cfo_refit_min_peaks=cli_require_size(key, value().c_str());
        else if (key=="--acq-span") o.acq_span=cli_require_size(key, value().c_str());
        else if (key=="--acq-step") o.acq_step=cli_require_size(key, value().c_str());
        else if (key=="--acq-persist") o.acq_persist=cli_require_size(key, value().c_str());
        else if (key=="--acq-low") o.acq_low=cli_require_double(key, value().c_str());
        else if (key=="--acq-peak") o.acq_peak=cli_require_double(key, value().c_str());
        else if (key=="--acq-mode") o.acq_mode=value();
        else if (key=="--acq-xcorr-k-coh") o.acq_xcorr_k_coh=cli_require_size(key, value().c_str());
        else if (key=="--acq-xcorr-g-fast") o.acq_xcorr_g_fast=cli_require_size(key, value().c_str());
        else if (key=="--acq-xcorr-g-full") o.acq_xcorr_g_full=cli_require_size(key, value().c_str());
        else if (key=="--acq-xcorr-hop") o.acq_xcorr_hop=cli_require_size(key, value().c_str());
        else if (key=="--acq-xcorr-par-fast") o.acq_xcorr_par_fast=cli_require_double(key, value().c_str());
        else if (key=="--acq-xcorr-par") o.acq_xcorr_par=cli_require_double(key, value().c_str());
        else if (key=="--autocorr-when-locked") o.autocorr_when_locked=value();
        else if (key=="--tone-when-locked") o.tone_when_locked=value();
        else if (key=="--autocorr-resume-lookback") o.autocorr_resume_lookback=cli_require_i64(key, value().c_str());
        else if (key=="--timed-lead-us") o.timed_lead_us=cli_require_double(key, value().c_str());
        else if (key=="--timed-lookahead") o.timed_lookahead=cli_require_size(key, value().c_str());
        else if (key=="--timed-alignment") o.timed_alignment=cli_require_size(key, value().c_str());
        else if (key=="--timed-t0-ms") o.timed_t0_ms=cli_require_double(key, value().c_str());
        else if (key=="--res-dir") o.res_dir=value();
        else if (key=="--cir-udp") o.cir_udp=value();
        else if (key=="--sic") o.sic=value();
        else if (key=="--sic-backend") o.sic_backend=value();
        else if (key=="--sic-code") o.sic_code=cli_require_size(key, value().c_str());
        else if (key=="--sic-reps") o.sic_reps=cli_require_size(key, value().c_str());
        else if (key=="--sic-sfd") o.sic_sfd=value();
        else throw std::runtime_error("unknown option "+key);
    }
    // Resolve after parsing so --replay and --native-rate are order-independent.
    if (!mode_explicit && o.native_rate_hz == 1250e6 && o.replay.empty()) {
        o.mode = "timed";
        o.timed_live_uhd = true;
    }
    if (o.timed_live_uhd) {
        if (!sync_explicit) o.sync = "locked";
        if (!lead_explicit) o.timed_lead_us = 1000;
        if (!alignment_explicit) o.timed_alignment = 16;
    }
    return cli;
}

void validate_live_rx_config(LiveRxConfig& o)
{
    const bool x420_rate = o.native_rate_hz == 1250e6;
    if (!x420_rate && o.native_rate_hz != default_native_rate_hz)
        throw std::runtime_error("--native-rate must be 737280000 or 1250000000");
    if (!std::isfinite(o.master_clock_rate_hz) || o.master_clock_rate_hz < 0.0)
        throw std::runtime_error("--mcr must be finite and non-negative");
    if (x420_rate) {
        if ((o.mode == "timed" && !o.timed_live_uhd) || o.sic != "off")
            throw std::runtime_error("1250 MS/s requires --sic off and explicit --mode timed needs --timed-live-uhd without replay");
        if (!o.explicit_scan && (o.replay.empty() || o.acq_snapshot_ms > 0)) {
            o.interference = false;
            o.autocorr_when_locked = "suspend";
        }
        if (!o.tone_explicit) o.tone = false;
        if (!o.channel_explicit) o.channel = "0";
        if (!o.gain_explicit) o.gain = 38;
    }
    if (!o.workers || o.workers>32 || !o.capacity || o.capacity>1024 ||
        o.raw_blocks<6 || o.raw_blocks>4096 || !o.summary || o.seconds<0 ||
        !std::isfinite(o.seconds) || (o.cir!="full" && o.cir!="bypass" && o.cir!="auto"))
        throw std::runtime_error("invalid workers/queue/summary/duration/CIR configuration");
    if (o.mode!="continuous" && o.mode!="timed")
        throw std::runtime_error("--mode must be continuous or timed");
    if (o.print!="packets" && o.print!="summary")
        throw std::runtime_error("--print must be packets or summary");
    if (x420_rate && o.taps != "eq16" && o.taps != "wide")
        throw std::runtime_error("1250 MS/s --taps must be eq16 or wide");
    if (!x420_rate && o.taps!="quality" && o.taps!="eq32" && o.taps!="realtime" &&
        o.taps!="eq16" && o.taps!="ch250_eq16" && o.taps!="ch250_eq24" &&
        o.taps!="ch250_eq32" && o.taps!="ch250_eq48")
        throw std::runtime_error(
            "--taps must be quality, eq32, realtime, eq16, ch250_eq16, "
            "ch250_eq24, ch250_eq32 or ch250_eq48");
    if (o.sync!="acquire" && o.sync!="locked")
        throw std::runtime_error("--sync must be acquire or locked");
    // Strict on|off: unlike --tone/--fused (which treat anything but "off" as
    // on) these two change what the lock and the demodulator consider a
    // success, so a typo must fail closed instead of silently picking a mode.
    if (o.lock_fcs!="on" && o.lock_fcs!="off")
        throw std::runtime_error("--lock-fcs must be on or off");
    if (o.stop_after_sfd!="on" && o.stop_after_sfd!="off")
        throw std::runtime_error("--stop-after-sfd must be on or off");
    if (o.stop_after_cir!="on" && o.stop_after_cir!="off")
        throw std::runtime_error("--stop-after-cir must be on or off");
    if (o.lock_fcs == "on" && (o.stop_after_sfd == "on" || o.stop_after_cir == "on"))
        throw std::runtime_error("stopping before payload decoding requires --lock-fcs off");
    if (o.stop_after_sfd == "on" && o.stop_after_cir == "on")
        throw std::runtime_error("select only one of --stop-after-sfd and --stop-after-cir");
    if (!(o.tone_period_ms > 0.0) || !(o.tone_training_ms > 0.0) ||
        o.tone_training_ms >= o.tone_period_ms)
        throw std::runtime_error("invalid --tone-period-ms/--tone-training-ms");
    if (o.ondemand!="auto" && o.ondemand!="on" && o.ondemand!="off")
        throw std::runtime_error("--ondemand must be auto, on or off");
    if (o.cfo_refit!="legacy" && o.cfo_refit!="auto" && o.cfo_refit!="always")
        throw std::runtime_error("--cfo-refit must be auto or always (legacy = always)");
    if (!(o.cfo_refit_skip_rad > 0.0) || !std::isfinite(o.cfo_refit_skip_rad))
        throw std::runtime_error("--cfo-refit-skip-rad must be finite and > 0");
    if (o.acq_step == 0 || o.acq_span < o.acq_step || (o.acq_span % o.acq_step) != 0)
        throw std::runtime_error("--acq-span must be a positive multiple of --acq-step");
    if (o.acq_persist == 0)
        throw std::runtime_error("--acq-persist must be > 0");
    if (!(o.acq_low > 0.0) || o.acq_low >= 1.0 || !std::isfinite(o.acq_low) ||
        !(o.acq_peak >= o.acq_low) || o.acq_peak >= 1.0 || !std::isfinite(o.acq_peak))
        throw std::runtime_error("--acq-low/--acq-peak must satisfy 0 < low <= peak < 1");
    // Preamble cross-correlation frontend parameters.  These are validated in
    // BOTH modes on purpose: a typo must fail closed at startup even when
    // --acq-mode autocorr is still selected, so a later mode flip cannot
    // silently accept a bad value that was already on the command line.  All
    // defaults are within range, so the default autocorr path is unaffected.
    if (o.acq_mode != "autocorr" && o.acq_mode != "xcorr")
        throw std::runtime_error("--acq-mode must be autocorr or xcorr");
    if (o.acq_xcorr_k_coh < 1 || o.acq_xcorr_k_coh > 32)
        throw std::runtime_error("--acq-xcorr-k-coh must be in 1..32");
    if (o.acq_xcorr_g_fast < 1 || o.acq_xcorr_g_full < o.acq_xcorr_g_fast)
        throw std::runtime_error(
            "--acq-xcorr-g-fast/--acq-xcorr-g-full must satisfy 1 <= g_fast <= g_full");
    if (o.acq_xcorr_g_full > 64)
        throw std::runtime_error("--acq-xcorr-g-full must be <= 64");
    if (o.acq_xcorr_hop > 256)
        throw std::runtime_error("--acq-xcorr-hop must be <= 256 (0 = auto)");
    if (!std::isfinite(o.acq_xcorr_par_fast) || !std::isfinite(o.acq_xcorr_par) ||
        !(o.acq_xcorr_par_fast > 1.0) || !(o.acq_xcorr_par > 1.0) ||
        !(o.acq_xcorr_par_fast <= o.acq_xcorr_par))
        throw std::runtime_error(
            "--acq-xcorr-par-fast/--acq-xcorr-par must satisfy 1.0 < par_fast <= par (finite)");
    // Locked-state scan policy.  Resolve it here, BEFORE the device/replay
    // source is opened: `suspend` with --interference on must fail closed at
    // startup instead of silently disabling interference monitoring.
    if (o.autocorr_resume_lookback < -1)
        throw std::runtime_error("--autocorr-resume-lookback must be >= -1 "
                                 "(-1 = acq_span + window)");
    const runtime::rx::ScanWhenLockedMode when_locked =
        parse_scan_when_locked(o.autocorr_when_locked);
    try {
        o.autocorr_suspend =
            runtime::rx::resolve_scan_suspend(when_locked, o.interference);
    } catch (const std::invalid_argument& e) {
        throw std::invalid_argument(
            std::string(e.what()) +
            " (--autocorr-when-locked suspend requires --interference off)");
    }
    // Locked silent-region tone policy.  `window` only makes sense when the
    // frontend scan is suspended (otherwise it would scan a range that was
    // never written to the ring) and when the continuous scheduler owns the
    // ring geometry (timed mode has planned gaps and no locked idle region).
    // Fail closed at startup instead of silently falling back to `full`.
    if (o.tone_when_locked != "full" && o.tone_when_locked != "window")
        throw std::runtime_error("--tone-when-locked must be full or window");
    if (o.tone_when_locked == "window" && !o.autocorr_suspend)
        throw std::runtime_error(
            "--tone-when-locked window requires --autocorr-when-locked suspend "
            "(the frontend must be paused before the ring may contain holes)");
    if (o.tone_when_locked == "window" && o.mode == "timed")
        throw std::runtime_error(
            "--tone-when-locked window is not supported with --mode timed");
    if (!o.fused) {
        UWB_LOG_WARN("openuwb_rx",
                     "Warning: --fused off is deprecated; --fused on is the "
                     "supported path (internal full-stream fallback remains "
                     "active).");
    }
    o.ondemand_resolved =
        (o.ondemand == "auto") ? o.fused : (o.ondemand == "on");
    if (!(o.period_ms>0.0) || !std::isfinite(o.period_ms))
        throw std::runtime_error("invalid --period-ms");
    if (o.locked_roi==0 || o.lock_observations<2 || o.holdover==0 ||
        o.reacquire<=o.holdover || o.lock_residual_limit<0.0 ||
        !std::isfinite(o.lock_residual_limit) || o.timed_lookahead==0 ||
        o.timed_alignment==0 || o.timed_t0_ms<0.0 ||
        !std::isfinite(o.timed_t0_ms))
        throw std::runtime_error("invalid lock/timed configuration");
    if (o.locked_pre_guard == 0)
        throw std::runtime_error("--locked-pre-guard must be > 0");
    // Optional SIC stage.  Every enum and range is fail-closed even while the
    // stage is off, so a later `--sic` flip cannot silently accept a typo that
    // was already on the command line.
    if (o.sic != "off" && o.sic != "preamble" && o.sic != "full" &&
        o.sic != "auto")
        throw std::runtime_error(
            "--sic must be off, preamble, full or auto");
    if (o.sic_backend != "ipatov" && o.sic_backend != "discrete" &&
        o.sic_backend != "path")
        throw std::runtime_error(
            "--sic-backend must be ipatov, discrete or path");
    if (o.sic_code < 9 || o.sic_code > 12)
        throw std::runtime_error("--sic-code must be an HRP code index 9..12");
    if (o.sic_reps == 0 || o.sic_reps > 2048)
        throw std::runtime_error("--sic-reps must be in 1..2048");
    const char* sic_sfd = normalize_sic_sfd(o.sic_sfd);
    if (!sic_sfd)
        throw std::runtime_error(
            "--sic-sfd must be dw-8, 4z1, 4z2, 4z3, 4z4 or ieee");
    if (o.sic != "off" && o.sic_backend == "ipatov" &&
        !sic_ipatov_reps(o.sic_reps))
        throw std::runtime_error(
            "--sic-backend ipatov supports --sic-reps 64, 128 or 256");
    // Keep the canonical demod table name for the session and for the SIC
    // configuration hash.
    o.sic_sfd = sic_sfd;
    if (o.timed_live_uhd && (o.tone || o.mode != "timed" || !o.replay.empty() || !x420_rate || o.acq_snapshot_ms > 0 ||
        !(o.timed_acquire_burst_ms > 0 && o.timed_acquire_burst_ms <= 50) ||
        !(o.timed_lead_us > 0 && o.timed_lead_us <= 100000) ||
        o.timed_lookahead > 16 || o.timed_alignment > 1024))
        throw std::runtime_error("invalid --timed-live-uhd configuration (requires tone off and no continuous snapshot)");
    if (o.mode=="timed" && o.replay.empty() && !o.timed_live_uhd)
        throw std::runtime_error("--mode timed requires --replay: the device-timed "
                                 "UHD command path is not validated on hardware yet");
}

} // namespace apps
} // namespace openuwb
