/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "console_reporter.h"

namespace openuwb {
namespace apps {

void print_live_help()
{
        std::cout << "Native DW3000 live receiver. Defaults: X410 ch3/RX1, code10/256/4z2/6M8, STS off.\n"
                "--args DEVICE_ARGS --channel 3 --antenna RX1 --subdev SPEC --freq HZ --gain DB\n"
                "--seconds 0 (until Ctrl+C) --workers 2 --queue 24 --raw-blocks 128\n"
                "--summary 50 (report every N packets; N=100 is 0.1 s at a 1 ms period)\n"
                "--print packets|summary (default packets; summary suppresses per-packet lines)\n"
                "--cir full|auto|bypass (default full)\n"
                "--adaptive-cir-taps on|off (default on; Full CIR PHR/payload)\n"
                "--replay FILE (paced diagnostic, no hardware)\n"
                "--mode continuous|timed (1250 MS/s live defaults to timed, otherwise continuous)\n"
                "--timed-live-uhd --timed-acquire-burst-ms 15 (X420 live, blind acquisition then scheduled windows)\n"
                "--rx-trace PATH --ring-lease auto|hold|early-copy --ring-protect-timeout-us N\n"
                "--acq-snapshot-ms MS (1250 continuous live default 15, 0 disables async)\n"
                "--sync acquire|locked (default locked for timed UHD, otherwise acquire)\n"
                "--period-ms 5 --pre-guard N --post-guard N (native samples)\n"
                "--locked-pre-guard N (pre-guard while LOCKED, default 8192; the\n"
                "  acquire/holdover/reacquire states keep the wide --pre-guard)\n"
                "--locked-roi N (bounded first-SYNC half-width, default 256)\n"
                "--lock-observations 3 --holdover 3 --reacquire 8\n"
                "--lock-residual-limit N (grid residual outlier limit in native samples;\n"
                "  0 = auto max(512, locked_roi_native))\n"
                "--lock-fcs on|off (default on; off drops the FCS requirement from\n"
                "  target identity, for low-SNR runs where the payload never decodes.\n"
                "  The lock then discriminates by grid residual)\n"
                "--stop-after-sfd on|off (default off; on stops demod after the SFD,\n"
                "  skipping PHR/payload, the --cir auto Full retry and the\n"
                "  FCS-based interference diagnostic)\n"
                "--stop-after-cir on|off (default off; on stops demod after\n"
                "  standalone CIR estimation, skipping CMF/PHR/payload)\n"
                "--interference on|off (default on)\n"
                "--autocorr-when-locked scan|suspend|auto (default scan;\n"
                "  suspend pauses the autocorrelation scan while the lock is\n"
                "  tracking and requires --interference off;\n"
                "  auto = suspend when --interference off, else scan)\n"
                "--autocorr-resume-lookback N (default -1 = acq_span+window;\n"
                "  0 = resume at current end; N is native samples)\n"
                "--tone on|off (fixed-tone cancellation, default on)\n"
                "--tone-period-ms 20 --tone-training-ms 0.5 (model cadence)\n"
                "--tone-when-locked full|window (default full; window skips the\n"
                "  locked silent regions and only cancels target-window samples;\n"
                "  requires --autocorr-when-locked suspend and continuous mode)\n"
                "--fused on|off (fused payload+PHR CMF, default on; 'off' is deprecated)\n"
                "--sfo-from-cfo on|off (derive SFO/period from Stage-2 CFO and --freq, default on)\n"
                "--fused-gate-ppm 6.468 (integer chip-grid admission; ceiling = 1 sample of drift)\n"
                "--ondemand auto|on|off (on-demand soft-chip prefix, default auto = follow --fused)\n"
                "--cfo-refit legacy|auto|skip (SFD-anchored CFO refit + second full-frame\n"
                "  derotation; default legacy = always.  auto keeps the Stage-2 estimate\n"
                "  when the two fits differ by <= --cfo-refit-skip-rad of accumulated\n"
                "  phase and the single-pass range covers the packet; skip forces it)\n"
                "--cfo-refit-skip-rad 0.10 (auto threshold, rad over the rotated span)\n"
                "--cfo-refit-min-peaks 64 (auto: minimum Stage-2 peaks)\n"
                "--acq-span 192000 --acq-step 64 --acq-persist 12000 (autocorrelation window, block stride & plateau span)\n"
                "--acq-low 0.00015 --acq-peak 0.00030 (autocorrelation plateau & peak gates)\n"
                "--acq-mode autocorr|xcorr (default autocorr; xcorr selects the\n"
                "  folded preamble cross-correlation frontend)\n"
                "--acq-xcorr-k-coh 4 --acq-xcorr-g-fast 6 --acq-xcorr-g-full 16\n"
                "  (xcorr: coherent fold symbols, Stage-1 early-exit groups and\n"
                "  Stage-2 confirmation groups; 1<=k_coh<=32, 1<=g_fast<=g_full<=64)\n"
                "--acq-xcorr-hop 128 (xcorr scan step in symbols, <=256, 0 = auto)\n"
                "--acq-xcorr-par-fast 4.5 --acq-xcorr-par 6.5\n"
                "  (xcorr: Stage-1 / Stage-2 PAR gates, 1.0 < par_fast <= par)\n"
                "--timed-lead-us 300 --timed-lookahead 4 --timed-alignment 4 (timed UHD uses 1000/4/16)\n"
                "--timed-t0-ms 0 (first expected target time for timed replay)\n"
                "--taps eq16|realtime|eq32|quality|ch250_eq16|ch250_eq24|ch250_eq32|ch250_eq48\n"
                "  (resampler Hpad 16|24|32|48; ch250_* = 250 MHz 3-band remez\n"
                "  channel set; default eq16)\n"
                "--sic off|preamble|full|auto (default off: no SIC allocation/work)\n"
                "  preamble = subtract the known interferer SYNC+SFD; full = subtract\n"
                "  the decoded full interferer packet (strict); auto = full, falling\n"
                "  back to preamble when the interferer payload cannot be decoded\n"
                "--sic-backend ipatov|discrete|path (default ipatov)\n"
                "--sic-code 9..12 (interferer HRP code, default 11)\n"
                "--sic-reps N (interferer SYNC repetitions, default 128)\n"
                "--sic-sfd dw-8|4z1|4z2|4z3|4z4|ieee (default dw-8)\n"
                "--res-dir DIR (runtime resources: resampler taps + preamble template;\n"
                "  default: $UWB_RESOURCE_DIR or $UWB_TESTDATA_DIR or the installed\n"
                "  resource dir, then the build-tree testdata fallback)\n";

}

} // namespace apps
} // namespace openuwb
