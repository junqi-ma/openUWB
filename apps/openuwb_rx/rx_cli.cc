/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * CLI parsing and fail-closed validation for uwb_dw3000_live.
 */
#include "rx_cli.h"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <openuwb/runtime/rx/scan_gate.h>

namespace openuwb {
namespace app {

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

size_t parse_strict_size(const std::string& key, const std::string& text)
{
    size_t used = 0;
    unsigned long value = 0;
    try {
        value = std::stoul(text, &used, 10);
    } catch (const std::exception&) {
        throw std::runtime_error("invalid integer for " + key + ": " + text);
    }
    if (used != text.size())
        throw std::runtime_error("invalid integer for " + key + ": " + text);
    return static_cast<size_t>(value);
}

} // namespace

// Runtime resource root for the resampler taps + preamble template.
// Resolution order (first existing directory wins):
//   1. --res-dir <dir>
//   2. $UWB_RESOURCE_DIR
//   3. $UWB_TESTDATA_DIR
//   4. the installed resource dir (UWB_INSTALL_RESOURCE_DIR, compiled in)
//   5. the build-tree data fallback (UWB_SOURCE_DATA_DIR, compiled in)
//   6. the build-tree testdata fallback (UWB_TESTDATA_DIR, compiled in)
// An installed binary therefore never depends on a source checkout, an old
// build tree, RPATH or PYTHONPATH; the source-tree path is only a build-tree
// convenience and never refers to another worktree.
std::string resolve_res_dir(const LiveRxConfig& o)
{
    namespace fs = std::filesystem;
    const char* env_res = std::getenv("UWB_RESOURCE_DIR");
    const char* env_td  = std::getenv("UWB_TESTDATA_DIR");
    std::vector<std::string> candidates;
    if (!o.res_dir.empty()) candidates.push_back(o.res_dir);
    if (env_res && *env_res) candidates.push_back(env_res);
    if (env_td && *env_td) candidates.push_back(env_td);
#ifdef UWB_INSTALL_RESOURCE_DIR
    candidates.push_back(UWB_INSTALL_RESOURCE_DIR);
#endif
#ifdef UWB_SOURCE_DATA_DIR
    candidates.push_back(UWB_SOURCE_DATA_DIR);
#endif
#ifdef UWB_TESTDATA_DIR
    candidates.push_back(UWB_TESTDATA_DIR);
#endif
    for (const auto& c : candidates) {
        std::error_code ec;
        if (fs::is_directory(c, ec))
            return c;
    }
    throw std::runtime_error(
        "resource directory not found; pass --res-dir <dir> or set "
        "UWB_RESOURCE_DIR (looked in: " +
        [&]{ std::string all; for (const auto& c : candidates) { all += c; all += "; "; } return all; }() +
        ")");
}


LiveRxCli parse_live_rx_cli(int argc, char** argv)
{
    LiveRxCli cli;
    LiveRxConfig& o = cli.config;
    for (int i=1; i<argc; ++i) {
        const std::string key=argv[i];
        auto value=[&] { if (++i>=argc) throw std::runtime_error("missing value for "+key); return std::string(argv[i]); };
        if (key=="--help") { cli.help = true; return cli; }
        else if (key=="--args") o.args=value();
        else if (key=="--channel") o.channel=value();
        else if (key=="--antenna") o.antenna=value();
        else if (key=="--subdev") o.subdev=value();
        else if (key=="--freq") o.freq=std::stod(value());
        else if (key=="--gain") o.gain=std::stod(value());
        else if (key=="--seconds") o.seconds=std::stod(value());
        else if (key=="--workers") o.workers=std::stoul(value());
        else if (key=="--queue") o.capacity=std::stoul(value());
        else if (key=="--raw-blocks") o.raw_blocks=std::stoul(value());
        else if (key=="--summary") o.summary=std::stoul(value());
        else if (key=="--cir") o.cir=value();
        else if (key=="--taps") o.taps=value();
        else if (key=="--print") o.print=value();
        else if (key=="--replay") o.replay=value();
        else if (key=="--mode") o.mode=value();
        else if (key=="--sync") o.sync=value();
        else if (key=="--par-only") o.par_only=value();
        else if (key=="--period-ms") o.period_ms=std::stod(value());
        else if (key=="--post-guard") o.post_guard=std::stoul(value());
        else if (key=="--locked-pre-guard") o.locked_pre_guard=std::stoul(value());
        else if (key=="--locked-roi") o.locked_roi=std::stoul(value());
        else if (key=="--locked-timing") o.locked_timing=value();
        else if (key=="--lock-fcs") o.lock_fcs=value();
        else if (key=="--stop-after-sfd") o.stop_after_sfd=value();
        else if (key=="--stop-after-cir") o.stop_after_cir=value();
        else if (key=="--timing-sparse") o.timing_sparse=value();
        else if (key=="--timing-shaped") o.timing_shaped=value();
        else if (key=="--lock-observations") o.lock_observations=std::stoul(value());
        else if (key=="--holdover") o.holdover=std::stoul(value());
        else if (key=="--reacquire") o.reacquire=std::stoul(value());
        else if (key=="--lock-residual-limit") o.lock_residual_limit=std::stod(value());
        else if (key=="--interference") o.interference=(value()!="off");
        else if (key=="--tone") o.tone=(value()!="off");
        else if (key=="--tone-period-ms") o.tone_period_ms=std::stod(value());
        else if (key=="--tone-training-ms") o.tone_training_ms=std::stod(value());
        else if (key=="--fused") o.fused=(value()!="off");
        else if (key=="--sfo-from-cfo") o.sfo_from_cfo=(value()!="off");
        else if (key=="--fused-gate-ppm") o.fused_gate_ppm=std::stod(value());
        else if (key=="--ondemand") o.ondemand=value();
        else if (key=="--cfo-refit") o.cfo_refit=value();
        else if (key=="--cfo-refit-skip-rad") o.cfo_refit_skip_rad=std::stod(value());
        else if (key=="--cfo-refit-min-peaks") o.cfo_refit_min_peaks=std::stoul(value());
        else if (key=="--acq-span") o.acq_span=std::stoul(value());
        else if (key=="--acq-step") o.acq_step=std::stoul(value());
        else if (key=="--acq-persist") o.acq_persist=std::stoul(value());
        else if (key=="--acq-low") o.acq_low=std::stod(value());
        else if (key=="--acq-peak") o.acq_peak=std::stod(value());
        else if (key=="--acq-mode") o.acq_mode=value();
        else if (key=="--acq-xcorr-k-coh") o.acq_xcorr_k_coh=parse_strict_size(key,value());
        else if (key=="--acq-xcorr-g-fast") o.acq_xcorr_g_fast=parse_strict_size(key,value());
        else if (key=="--acq-xcorr-g-full") o.acq_xcorr_g_full=parse_strict_size(key,value());
        else if (key=="--acq-xcorr-hop") o.acq_xcorr_hop=parse_strict_size(key,value());
        else if (key=="--acq-xcorr-par-fast") o.acq_xcorr_par_fast=std::stod(value());
        else if (key=="--acq-xcorr-par") o.acq_xcorr_par=std::stod(value());
        else if (key=="--autocorr-when-locked") o.autocorr_when_locked=value();
        else if (key=="--tone-when-locked") o.tone_when_locked=value();
        else if (key=="--autocorr-resume-lookback") o.autocorr_resume_lookback=std::stoll(value());
        else if (key=="--timed-lead-us") o.timed_lead_us=std::stod(value());
        else if (key=="--timed-lookahead") o.timed_lookahead=std::stoul(value());
        else if (key=="--timed-alignment") o.timed_alignment=std::stoul(value());
        else if (key=="--timed-t0-ms") o.timed_t0_ms=std::stod(value());
        else if (key=="--res-dir") o.res_dir=value();
        else if (key=="--cir-udp") o.cir_udp=value();
        else if (key=="--sic") o.sic=value();
        else if (key=="--sic-backend") o.sic_backend=value();
        else if (key=="--sic-code") o.sic_code=parse_strict_size(key,value());
        else if (key=="--sic-reps") o.sic_reps=parse_strict_size(key,value());
        else if (key=="--sic-sfd") o.sic_sfd=value();
        else throw std::runtime_error("unknown option "+key);
    }
    return cli;
}

void validate_live_rx_config(LiveRxConfig& o)
{
    if (!o.workers || o.workers>32 || !o.capacity || o.capacity>1024 ||
        o.raw_blocks<6 || o.raw_blocks>4096 || !o.summary || o.seconds<0 ||
        !std::isfinite(o.seconds) || (o.cir!="full" && o.cir!="bypass" && o.cir!="auto"))
        throw std::runtime_error("invalid workers/queue/summary/duration/CIR configuration");
    if (o.mode!="continuous" && o.mode!="timed")
        throw std::runtime_error("--mode must be continuous or timed");
    if (o.print!="packets" && o.print!="summary")
        throw std::runtime_error("--print must be packets or summary");
    if (o.taps!="quality" && o.taps!="eq32" && o.taps!="realtime" &&
        o.taps!="eq16" && o.taps!="ch250_eq16" && o.taps!="ch250_eq24" &&
        o.taps!="ch250_eq32" && o.taps!="ch250_eq48")
        throw std::runtime_error(
            "--taps must be quality, eq32, realtime, eq16, ch250_eq16, "
            "ch250_eq24, ch250_eq32 or ch250_eq48");
    if (o.sync!="acquire" && o.sync!="locked")
        throw std::runtime_error("--sync must be acquire or locked");
    if (o.par_only!="off" && o.par_only!="sync" && o.par_only!="sfd" &&
        o.par_only!="both" && o.par_only!="guarded" && o.par_only!="window3" &&
        o.par_only!="window3-sfd")
        throw std::runtime_error(
            "--par-only must be off, sync, sfd, both, guarded, window3, or window3-sfd");
    if (o.locked_timing!="grid" && o.locked_timing!="legacy")
        throw std::runtime_error("--locked-timing must be grid or legacy");
    // Strict on|off: unlike --tone/--fused (which treat anything but "off" as
    // on) these two change what the lock and the demodulator consider a
    // success, so a typo must fail closed instead of silently picking a mode.
    if (o.lock_fcs!="on" && o.lock_fcs!="off")
        throw std::runtime_error("--lock-fcs must be on or off");
    if (o.stop_after_sfd!="on" && o.stop_after_sfd!="off")
        throw std::runtime_error("--stop-after-sfd must be on or off");
    if (o.stop_after_cir!="on" && o.stop_after_cir!="off")
        throw std::runtime_error("--stop-after-cir must be on or off");
    if (o.timing_sparse!="on" && o.timing_sparse!="off")
        throw std::runtime_error("--timing-sparse must be on or off");
    if (o.timing_shaped!="auto" && o.timing_shaped!="on" && o.timing_shaped!="off")
        throw std::runtime_error("--timing-shaped must be auto, on or off");
    // The shaped path reproduces the DENSE metric scale and lag convention; it
    // is not a drop-in for the sparse peak-sample convention, so combining the
    // two would silently mix conventions. Make the intended mode explicit.
    if (o.timing_shaped=="on" && o.timing_sparse=="on")
        throw std::runtime_error("--timing-shaped on requires --timing-sparse off");
    if (!(o.tone_period_ms > 0.0) || !(o.tone_training_ms > 0.0) ||
        o.tone_training_ms >= o.tone_period_ms)
        throw std::runtime_error("invalid --tone-period-ms/--tone-training-ms");
    if (o.ondemand!="auto" && o.ondemand!="on" && o.ondemand!="off")
        throw std::runtime_error("--ondemand must be auto, on or off");
    if (o.cfo_refit!="legacy" && o.cfo_refit!="auto" && o.cfo_refit!="skip")
        throw std::runtime_error("--cfo-refit must be legacy, auto or skip");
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
    // The gate is a drift budget: above the physical ceiling (1 sample over the
    // 127 B payload = 6.5 ppm) the integer grid cannot stay on the correlation
    // peak, so accepting it would produce silently wrong soft chips.
    if (!(o.fused_gate_ppm > 0.0) || !std::isfinite(o.fused_gate_ppm) ||
        o.fused_gate_ppm > openuwb::hrp::rx::kIntegerGridCeilingPpm)
        throw std::runtime_error("--fused-gate-ppm must be in (0, 6.468] "
                                 "(1 sample of drift over the 127 B payload)");
    if (!o.fused) {
        std::cerr << "Warning: --fused off is deprecated; --fused on is the "
                     "supported path (internal full-stream fallback remains "
                     "active).\n";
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
    // The timed UHD command path is NOT enabled: it must be validated on a
    // board before it can be claimed.  Failing closed here is deliberate.
    if (o.mode=="timed" && o.replay.empty())
        throw std::runtime_error("--mode timed requires --replay: the device-timed "
                                 "UHD command path is not validated on hardware yet");
}

} // namespace app
} // namespace openuwb
