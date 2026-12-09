#!/usr/bin/env python3
"""One-command launcher for ``openuwb_radar`` with a live CIR heatmap.

This wraps the native ``openuwb_radar`` app so a single Python command can

  * configure every common radar parameter (device, channels, gains, code,
    PRI, calibration, ...) on the command line or through a JSON config file;
  * start the radar and receive its UCR5 CIR datagrams on localhost;
  * draw a rolling |CIR| heatmap (tap x pulse) and a mean-CIR / peak-tap view
    in real time;
  * write the heatmap (and an optional summary) to disk periodically and on
    exit, plus the usual ``<output>.ucr4`` / ``<output>.jsonl`` raw capture.

Examples
--------
Live view on the X410 link used by this repo (TX ch0 TX/RX0 -> RX ch3 RX1):

    ./apps/openuwb_radar/openuwb_radar_live.py

Headless run that only stores the heatmap (no GUI / no display needed):

    ./apps/openuwb_radar/openuwb_radar_live.py --no-plot --pulses 500 \\
        --output /tmp/radar/exp/echo

Smoke test with the deterministic fake backend (no hardware):

    ./apps/openuwb_radar/openuwb_radar_live.py --fake-backend --pulses 30 \\
        --no-plot --output /tmp/radar/fake/echo

Everything can also be put in a JSON file and overridden on the CLI:

    ./apps/openuwb_radar/openuwb_radar_live.py --config radar.json

JSON keys are the ``argparse`` destination names (``underscores``), e.g.
``{"cal_delay_native": 364, "gain_rx": 60, "pulses": 2000}``.

The radar app already writes the raw capture itself (``--output``); this
script adds the live/periodic heatmap.  A per-pulse normalization is used for
the heatmap (each row is ``dB re that pulse's peak``) so the first path stays
visible even when the absolute level drifts; the peak-tap/SNR panel tracks the
absolute behaviour.  Tap-to-range uses 1 tap = 1/998.4 MHz = 1.0016 ns, i.e.
0.1501 m round trip, with ``--cir-pre`` as the CIR axis origin.

This file is a user-facing tool, not part of the installed binaries.
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque

import numpy as np

WORK_RATE_HZ = 998.4e6
NS_PER_TAP = 1e9 / WORK_RATE_HZ
M_PER_TAP = 299792458.0 / (2.0 * WORK_RATE_HZ)

MAGIC_V5 = b"UCR5"
HDR_V5 = struct.Struct("<4sIHHHHffiIddfiHHHBB")
STATUS_NAME = {
    0: "ok",
    1: "sfd_failed",
    2: "timing_failed",
    3: "cir_failed",
    4: "other",
}

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


# ---------------------------------------------------------------------------
# UCR5 parsing (same layout as tools/radar/cir_udp_recv.py)
# ---------------------------------------------------------------------------
def parse_ucr5(data):
    """Return a dict for one UCR5 datagram, or raise ValueError."""
    if len(data) < HDR_V5.size or data[:4] != MAGIC_V5:
        raise ValueError("not a UCR5 datagram (%d bytes)" % len(data))
    (magic, pulse_id, status, tap_count, rep_index, rep_count, sfd, peak,
     peak_tap, est_us, freq_hz, freq_off, cir_scale, jam_delay_native,
     overlap_reps, sense_reps, jam_reps, overlap_side, _reserved) = \
        HDR_V5.unpack_from(data)
    payload = data[HDR_V5.size:]
    if len(payload) != tap_count * 4:
        raise ValueError("UCR5 payload %d bytes != tap_count %d * 4"
                         % (len(payload), tap_count))
    iq = np.frombuffer(payload, dtype="<i2").reshape(-1, 2)
    taps = (iq[:, 0].astype(np.float32)
            + 1j * iq[:, 1].astype(np.float32)) * np.float32(cir_scale)
    return {
        "pulse_id": int(pulse_id),
        "status_code": int(status),
        "status": STATUS_NAME.get(int(status), "other"),
        "tap_count": int(tap_count),
        "peak_tap": int(peak_tap),
        "sfd_metric": float(sfd),
        "cir_scale": float(cir_scale),
        "freq_hz": float(freq_hz),
        "taps": taps.astype(np.complex64),
    }


# ---------------------------------------------------------------------------
# Live state shared with the UDP receiver thread
# ---------------------------------------------------------------------------
class LiveState:
    def __init__(self, history):
        self.lock = threading.Lock()
        self.mag = deque(maxlen=history)
        self.peaks = deque(maxlen=history)
        self.snr = deque(maxlen=history)
        self.total = 0
        self.ok = 0
        self.bad = 0
        self.failed = 0
        self.last = None
        self.n_taps = None

    def snapshot(self):
        with self.lock:
            if not self.mag:
                return None
            arr = np.asarray(self.mag, dtype=np.float32)
            peaks = np.asarray(self.peaks, dtype=np.int32)
            snr = np.asarray(self.snr, dtype=np.float32)
            return arr, peaks, snr, self.ok, self.total, self.bad, self.failed, self.last


def recv_worker(sock, state, stop_evt):
    while not stop_evt.is_set():
        try:
            data, _src = sock.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError:
            break
        try:
            rec = parse_ucr5(data)
        except ValueError:
            with state.lock:
                state.total += 1
                state.bad += 1
            continue
        taps = rec["taps"]
        with state.lock:
            state.total += 1
            state.last = rec
            if rec["status"] != "ok" or taps.size == 0:
                state.failed += 1
                continue
            if state.n_taps is None:
                state.n_taps = taps.size
            elif taps.size != state.n_taps:
                state.bad += 1
                continue
            mag = np.abs(taps)
            peak = int(np.argmax(mag))
            peak_abs = float(mag[peak])
            med = float(np.median(mag)) + 1e-12
            state.mag.append(mag.astype(np.float32))
            state.peaks.append(peak)
            state.snr.append(20.0 * np.log10(peak_abs / med))
            state.ok += 1


# ---------------------------------------------------------------------------
# Headless (Agg) rendering: dedicated heatmap + 4-panel summary
# ---------------------------------------------------------------------------
def _agg():
    try:
        import matplotlib
        matplotlib.use("Agg", force=False)
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
    except Exception as exc:  # pragma: no cover - environment dependent
        raise RuntimeError("matplotlib is required to save plots: %s" % exc)
    return Figure, FigureCanvasAgg


def _atomic_output(path, writer):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    tmp = "%s.tmp.%d" % (path, os.getpid())
    writer(tmp)
    os.replace(tmp, path)


def render_heatmap(path, mag, peaks, snr, title, args):
    """Save a standalone rolling heatmap (tap x pulse)."""
    Figure, FigureCanvasAgg = _agg()
    n, ntaps = mag.shape
    db = 20.0 * np.log10(mag / (mag.max(axis=1, keepdims=True) + 1e-12) + 1e-12)
    from matplotlib.ticker import MaxNLocator
    fig = Figure(figsize=(10.5, 6.2), dpi=args.dpi)
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    ax.yaxis.set_major_locator(MaxNLocator(integer=True))
    im = ax.imshow(db, aspect="auto", origin="lower", cmap="turbo",
                   vmin=args.db_min, vmax=args.db_max,
                   extent=[-0.5, ntaps - 0.5, -0.5, n - 0.5],
                   interpolation="nearest")
    ax.set_xlabel("tap (%.2f m round trip / %.3f ns per tap)"
                  % (M_PER_TAP, NS_PER_TAP))
    ax.set_ylabel("pulse #")
    ax.set_title("%s\n%d pulses, peak tap %.1f +- %.1f, peak/median %.1f dB"
                 % (title, n, peaks.mean(), peaks.std(), snr.mean()),
                 fontsize=10)
    cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.02)
    cb.set_label("|CIR| (dB re that pulse's peak)")
    sec = ax.secondary_xaxis(
        "top",
        functions=(lambda t: (t - args.cir_pre) * M_PER_TAP,
                   lambda m: m / M_PER_TAP + args.cir_pre))
    sec.set_xlabel("range from CIR origin (m)")
    fig.tight_layout()

    def _write(tmp):
        fig.savefig(tmp, format="png")

    _atomic_output(path, _write)


def render_summary(path, mag, peaks, snr, title, args):
    """Save the 4-panel offline-style summary for the collected pulses."""
    Figure, FigureCanvasAgg = _agg()
    n, ntaps = mag.shape
    taps = np.arange(ntaps)
    prof = mag.mean(axis=0)
    prof_db = 20.0 * np.log10(prof / prof.max() + 1e-12)
    db = 20.0 * np.log10(mag / mag.max() + 1e-12)

    fig = Figure(figsize=(13.0, 8.5), dpi=args.dpi)
    FigureCanvasAgg(fig)
    fig.suptitle("%s   (%d pulses, %d taps, %.1f ns/tap, %.2f m/tap)"
                 % (title, n, ntaps, NS_PER_TAP, M_PER_TAP), fontsize=10)

    a = fig.add_subplot(2, 2, 1)
    a.plot(taps, prof_db, lw=1.5)
    a.axvline(args.cir_pre, color="tab:red", ls="--", lw=1,
              label="CIR origin (tap %d)" % args.cir_pre)
    a.set_xlabel("tap")
    a.set_ylabel("dB re mean peak")
    a.set_title("average CIR profile")
    a.grid(alpha=0.3)
    a.legend(fontsize=8)

    a = fig.add_subplot(2, 2, 2)
    im = a.imshow(db, aspect="auto", origin="lower", cmap="turbo",
                  vmin=args.db_min, vmax=args.db_max,
                  extent=[-0.5, ntaps - 0.5, -0.5, n - 0.5],
                  interpolation="nearest")
    a.set_xlabel("tap")
    a.set_ylabel("pulse #")
    a.set_title("|CIR| waterfall (dB re global peak)")
    fig.colorbar(im, ax=a, fraction=0.046, pad=0.02)

    a = fig.add_subplot(2, 2, 3)
    from matplotlib.ticker import MaxNLocator
    a.yaxis.set_major_locator(MaxNLocator(integer=True))
    a.plot(np.arange(n), peaks, ".", ms=3)
    a.set_xlabel("pulse #")
    a.set_ylabel("peak tap")
    a.set_title("peak tap: mean %.2f  std %.2f  (min %d, max %d)"
                % (peaks.mean(), peaks.std(), peaks.min(), peaks.max()))
    a.grid(alpha=0.3)

    a = fig.add_subplot(2, 2, 4)
    a.plot(np.arange(n), snr, ".", ms=3, color="tab:green")
    a.set_xlabel("pulse #")
    a.set_ylabel("peak/median (dB)")
    a.set_title("CIR peak-to-median: mean %.1f dB, min %.1f dB"
                % (snr.mean(), snr.min()))
    a.grid(alpha=0.3)

    fig.tight_layout(rect=[0, 0, 1, 0.95])

    def _write(tmp):
        fig.savefig(tmp, format="png")

    _atomic_output(path, _write)


# ---------------------------------------------------------------------------
# Interactive view
# ---------------------------------------------------------------------------
def make_live_figure(args):
    import matplotlib
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
            or sys.platform.startswith(("win", "darwin"))):
        # Keyboard-only sessions usually have no GUI; do not hard fail, the
        # user may still want the periodic PNG snapshots.
        print("[live] no DISPLAY/WAYLAND_DISPLAY detected; the live window "
              "may not appear (PNGs are still saved)", flush=True)
    import matplotlib.pyplot as plt
    plt.ion()
    fig = plt.figure("openuwb_radar live", figsize=(10.5, 8.5))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.0, 2.1, 1.0], hspace=0.55)

    ax_prof = fig.add_subplot(gs[0])
    ax_prof.set_xlabel("tap (%.2f m round trip / %.3f ns per tap)"
                       % (M_PER_TAP, NS_PER_TAP))
    ax_prof.set_ylabel("dB re mean peak")
    ax_prof.grid(alpha=0.3)
    (line_prof,) = ax_prof.plot([], [], lw=1.4)
    origin_line = ax_prof.axvline(args.cir_pre, color="tab:red", ls="--", lw=1)

    ax_map = fig.add_subplot(gs[1])
    ax_map.set_xlabel("tap")
    ax_map.set_ylabel("pulse #")
    from matplotlib.ticker import MaxNLocator
    ax_map.yaxis.set_major_locator(MaxNLocator(integer=True))
    img = ax_map.imshow(np.full((1, 1), args.db_min), aspect="auto",
                        origin="lower", cmap="turbo", vmin=args.db_min,
                        vmax=args.db_max, interpolation="nearest")
    cbar = fig.colorbar(img, ax=ax_map, fraction=0.046, pad=0.02)
    cbar.set_label("|CIR| (dB re pulse peak)")

    ax_track = fig.add_subplot(gs[2])
    ax_track.set_xlabel("pulse #")
    ax_track.set_ylabel("peak tap", color="tab:blue")
    ax_track.grid(alpha=0.3)
    from matplotlib.ticker import MaxNLocator
    ax_track.yaxis.set_major_locator(MaxNLocator(integer=True))
    (line_peak,) = ax_track.plot([], [], ".", ms=4, color="tab:blue")
    ax_snr = ax_track.twinx()
    ax_snr.set_ylabel("peak/median (dB)", color="tab:green")
    (line_snr,) = ax_snr.plot([], [], "-", lw=0.8, color="tab:green", alpha=0.7)

    art = {
        "fig": fig,
        "plt": plt,
        "ax_prof": ax_prof,
        "ax_map": ax_map,
        "ax_track": ax_track,
        "ax_snr": ax_snr,
        "line_prof": line_prof,
        "origin_line": origin_line,
        "img": img,
        "line_peak": line_peak,
        "line_snr": line_snr,
    }
    return art


def update_live(art, state, args):
    snap = state.snapshot()
    if snap is None:
        return
    mag, peaks, snr, ok, total, bad, failed, last = snap
    n, ntaps = mag.shape

    prof = mag.mean(axis=0)
    prof_db = 20.0 * np.log10(prof / (prof.max() + 1e-12) + 1e-12)
    art["line_prof"].set_data(np.arange(ntaps), prof_db)
    art["ax_prof"].set_xlim(0, max(ntaps - 1, 1))
    art["ax_prof"].set_ylim(max(-60.0, float(prof_db.min()) - 3.0), 3.0)

    db = 20.0 * np.log10(mag / (mag.max(axis=1, keepdims=True) + 1e-12) + 1e-12)
    art["img"].set_data(db)
    art["img"].set_extent([-0.5, ntaps - 0.5, -0.5, n - 0.5])
    art["ax_map"].set_xlim(-0.5, ntaps - 0.5)
    art["ax_map"].set_ylim(-0.5, max(n - 0.5, 0.5))

    x = np.arange(n)
    art["line_peak"].set_data(x, peaks)
    art["line_snr"].set_data(x, snr)
    art["ax_track"].set_xlim(0, max(n - 1, 1))
    lo = max(0.0, float(peaks.min()) - 2.0)
    hi = float(peaks.max()) + 2.0
    art["ax_track"].set_ylim(lo, hi if hi > lo else lo + 1.0)
    art["ax_snr"].set_ylim(min(0.0, float(snr.min()) - 2.0),
                           max(10.0, float(snr.max()) + 2.0))

    peak_now = int(peaks[-1])
    snr_now = float(snr[-1])
    status = last["status"] if last else "-"
    freq = (last["freq_hz"] / 1e6) if last else 0.0
    art["fig"].suptitle(
        "pulses=%d ok=%d fail=%d bad=%d | taps=%d | peak_tap=%d "
        "peak/median=%.1f dB | status=%s | %.3f MHz"
        % (total, ok, failed, bad, ntaps, peak_now, snr_now, status, freq),
        fontsize=9)
    art["fig"].canvas.draw_idle()
    art["fig"].canvas.flush_events()
    try:
        art["plt"].pause(0.001)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def find_radar_bin(explicit):
    if explicit:
        return explicit
    env = os.environ.get("OPENUWB_RADAR_BIN")
    if env:
        return env
    candidate = os.path.join(_REPO_ROOT, "build", "dev-radar", "apps",
                             "openuwb_radar")
    if os.path.exists(candidate):
        return candidate
    found = shutil.which("openuwb_radar")
    return found or candidate


def build_parser():
    p = argparse.ArgumentParser(
        description="Run openuwb_radar and plot/store a live CIR heatmap.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--config", default="",
                   help="JSON file with argparse destination names as keys")

    g = p.add_argument_group("radar / UHD")
    g.add_argument("--radar-bin", default="",
                   help="openuwb_radar executable (default: env "
                        "OPENUWB_RADAR_BIN or build/dev-radar)")
    g.add_argument("--mode", default="monostatic", choices=["monostatic", "bistatic"])
    g.add_argument("--args", dest="device_args", default="addr=192.168.10.2",
                   metavar="DEVICE_ARGS")
    g.add_argument("--native-rate", type=float, default=737.28e6)
    g.add_argument("--freq", type=float, default=6489.6e6)
    g.add_argument("--tx-channel", type=int, default=0)
    g.add_argument("--rx-channel", type=int, default=3,
                   help="X410 rightmost RX port is UHD channel 3 (RX2)")
    g.add_argument("--tx-antenna", default="TX/RX0")
    g.add_argument("--rx-antenna", default="RX1")
    g.add_argument("--gain-tx", type=float, default=60.0)
    g.add_argument("--gain-rx", type=float, default=60.0)
    g.add_argument("--clock-source", default="internal")
    g.add_argument("--time-source", default="internal")
    g.add_argument("--workers", type=int, default=1)

    g = p.add_argument_group("waveform / CIR")
    g.add_argument("--code", type=int, default=9)
    g.add_argument("--sync-reps", type=int, default=64)
    g.add_argument("--sfd", default="4z2")
    g.add_argument("--psdu-hex", default="")
    g.add_argument("--pri-ms", type=float, default=5.0)
    g.add_argument("--pre-guard-us", type=float, default=2.0)
    g.add_argument("--range-m", type=float, default=15.0)
    g.add_argument("--tail-guard-us", type=float, default=4.1)
    g.add_argument("--cal-delay-native", type=float, default=364.0,
                   help="Per-link TX/RX delay in native samples. 364 is this "
                        "repo's X410 ch0->ch3 value; recalibrate if cabling, "
                        "ports or board change (0 disables)")
    g.add_argument("--peak-target-tap", type=float, default=0.0,
                   help=">0 enables the closed-loop peak-alignment control")
    g.add_argument("--cir-pre", type=int, default=16,
                   help="Leading taps; also the CIR axis origin used by plots")
    g.add_argument("--cir-post", type=int, default=100)
    g.add_argument("--cir-skip", type=int, default=10)
    g.add_argument("--cir-origin", default="tx", choices=["tx", "first-path"])
    g.add_argument("--require-sfd", action="store_true")
    g.add_argument("--decode-payload", default="on", choices=["on", "off"])
    g.add_argument("--sic", default="off", choices=["on", "off"])
    g.add_argument("--sic-code", type=int, default=10)
    g.add_argument("--sic-reps", type=int, default=64)
    g.add_argument("--sic-sfd", default="4z2")

    g = p.add_argument_group("run control")
    g.add_argument("--pulses", type=int, default=0,
                   help="Stop after N bursts (0 = until Ctrl-C/--duration-s)")
    g.add_argument("--duration-s", type=float, default=0.0)
    g.add_argument("--fake-backend", action="store_true")
    g.add_argument("--replay", default="")
    g.add_argument("--res-dir", default="",
                   help="Override the openuwb resource directory")
    g.add_argument("--output", default="",
                   help="Raw capture prefix: <output>.ucr4 + <output>.jsonl "
                        "(empty = do not write raw files)")
    g.add_argument("--extra-arg", action="append", default=[],
                   metavar="ARG",
                   help="Extra argument passed verbatim to openuwb_radar "
                        "(repeatable)")

    g = p.add_argument_group("live view / storage")
    g.add_argument("--udp-port", type=int, default=0,
                   help="Local UDP port for UCR5 records (0 = auto-pick)")
    g.add_argument("--history", type=int, default=2000,
                   help="Rolling pulse window kept for the live heatmap")
    g.add_argument("--refresh", type=float, default=0.1,
                   help="Live redraw period in seconds")
    g.add_argument("--plot", dest="plot", action="store_true", default=True,
                   help="Enable the live matplotlib window (default)")
    g.add_argument("--no-plot", dest="plot", action="store_false",
                   help="Disable the live window (still writes heatmaps)")
    g.add_argument("--heatmap-out", default="",
                   help="Heatmap PNG path (default: <output>_heatmap.png)")
    g.add_argument("--summary-out", default="",
                   help="Summary PNG path (default: <output>_summary.png)")
    g.add_argument("--save-every", type=int, default=500,
                   help="Write a heatmap snapshot every N accepted pulses "
                        "(0 = only at exit)")
    g.add_argument("--no-summary", action="store_true",
                   help="Do not write the 4-panel summary image")
    g.add_argument("--save-npz", action="store_true",
                   help="Also write <heatmap-out>.npz with the |CIR| matrix")
    g.add_argument("--db-min", type=float, default=-45.0)
    g.add_argument("--db-max", type=float, default=0.0)
    g.add_argument("--dpi", type=int, default=130)
    g.add_argument("--keep-ld-library-path", action="store_true",
                   help="Do not unset LD_LIBRARY_PATH for the child")
    g.add_argument("--dry-run", action="store_true",
                   help="Print the openuwb_radar command and exit")
    return p


def apply_config(parser, argv):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default="")
    known, _ = pre.parse_known_args(argv)
    if not known.config:
        return
    with open(known.config, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    valid = {a.dest for a in parser._actions if a.dest != "help"}
    unknown = sorted(set(cfg) - valid)
    if unknown:
        print("[config] ignoring unknown keys: %s" % ", ".join(unknown),
              file=sys.stderr)
    parser.set_defaults(**{k: v for k, v in cfg.items() if k in valid})


def derive_paths(args):
    output = os.path.abspath(args.output) if args.output else ""
    base = output if output else os.path.join(os.getcwd(), "radar_live")
    heatmap = args.heatmap_out or (base + "_heatmap.png")
    summary = args.summary_out or (base + "_summary.png")
    return output, os.path.abspath(heatmap), os.path.abspath(summary)


def build_child_cmd(args, radar_bin, udp_port):
    cmd = [radar_bin,
           "--mode", args.mode,
           "--args", args.device_args,
           "--native-rate", repr(args.native_rate),
           "--freq", repr(args.freq),
           "--tx-channel", str(args.tx_channel),
           "--rx-channel", str(args.rx_channel),
           "--tx-antenna", args.tx_antenna,
           "--rx-antenna", args.rx_antenna,
           "--gain-tx", repr(args.gain_tx),
           "--gain-rx", repr(args.gain_rx),
           "--clock-source", args.clock_source,
           "--time-source", args.time_source,
           "--workers", str(args.workers),
           "--code", str(args.code),
           "--sync-reps", str(args.sync_reps),
           "--sfd", args.sfd,
           "--pri-ms", repr(args.pri_ms),
           "--pre-guard-us", repr(args.pre_guard_us),
           "--range-m", repr(args.range_m),
           "--tail-guard-us", repr(args.tail_guard_us),
           "--cal-delay-native", repr(args.cal_delay_native),
           "--cir-pre", str(args.cir_pre),
           "--cir-post", str(args.cir_post),
           "--cir-skip", str(args.cir_skip),
           "--cir-origin", args.cir_origin,
           "--decode-payload", args.decode_payload,
           "--sic", args.sic,
           "--sic-code", str(args.sic_code),
           "--sic-reps", str(args.sic_reps),
           "--sic-sfd", args.sic_sfd,
           "--pulses", str(args.pulses),
           "--duration-s", repr(args.duration_s),
           "--udp-host", "127.0.0.1",
           "--udp-port", str(udp_port)]
    if args.psdu_hex:
        cmd += ["--psdu-hex", args.psdu_hex]
    if args.peak_target_tap > 0:
        cmd += ["--peak-target-tap", repr(args.peak_target_tap)]
    if args.require_sfd:
        cmd.append("--require-sfd")
    if args.fake_backend:
        cmd.append("--fake-backend")
    if args.replay:
        cmd += ["--replay", args.replay]
    if args.res_dir:
        cmd += ["--res-dir", args.res_dir]
    if args.output:
        cmd += ["--output", args.output]
    cmd += list(args.extra_arg)
    return cmd


def open_socket(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16 << 20)
    except OSError:
        pass
    s.bind(("127.0.0.1", port))
    s.settimeout(0.2)
    return s, s.getsockname()[1]


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    parser = build_parser()
    apply_config(parser, argv)
    args = parser.parse_args(argv)

    if args.history < 2:
        parser.error("--history must be >= 2")

    radar_bin = find_radar_bin(args.radar_bin)
    output_prefix, heatmap_path, summary_path = derive_paths(args)

    sock, udp_port = open_socket(args.udp_port)
    cmd = build_child_cmd(args, radar_bin, udp_port)
    if args.dry_run:
        print(shlex.join(cmd))
        sock.close()
        return 0

    if output_prefix:
        os.makedirs(os.path.dirname(output_prefix) or ".", exist_ok=True)
    os.makedirs(os.path.dirname(heatmap_path) or ".", exist_ok=True)

    print("[live] radar: %s" % radar_bin, flush=True)
    print("[live] command: %s" % shlex.join(cmd), flush=True)
    print("[live] UDP 127.0.0.1:%d -> heatmap %s" % (udp_port, heatmap_path),
          flush=True)

    env = os.environ.copy()
    if not args.keep_ld_library_path:
        env.pop("LD_LIBRARY_PATH", None)

    state = LiveState(args.history)
    recv_stop = threading.Event()
    recv = threading.Thread(target=recv_worker, args=(sock, state, recv_stop),
                            daemon=True)
    recv.start()

    stop_evt = threading.Event()

    def _on_signal(_signum, _frame):
        stop_evt.set()

    old_int = signal.signal(signal.SIGINT, _on_signal)
    old_term = signal.signal(signal.SIGTERM, _on_signal)

    try:
        proc = subprocess.Popen(cmd, cwd=_REPO_ROOT, env=env)
    except OSError as exc:
        recv_stop.set()
        sock.close()
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)
        print("[live] cannot start %s: %s" % (radar_bin, exc), file=sys.stderr)
        return 2

    art = None
    if args.plot:
        try:
            art = make_live_figure(args)
        except Exception as exc:  # headless or no GUI backend
            print("[live] live window disabled: %s" % exc, flush=True)

    next_save = args.save_every if args.save_every > 0 else 0
    last_draw = 0.0
    exit_code = 0
    try:
        while True:
            if proc.poll() is not None and stop_evt.is_set():
                break
            if stop_evt.is_set():
                break
            if proc.poll() is not None:
                # Let the UDP sink drain for a moment before stopping.
                time.sleep(0.3)
                break

            if art is not None:
                if not art["plt"].fignum_exists(art["fig"].number):
                    print("[live] window closed; continuing headless "
                          "(heatmaps still saved)", flush=True)
                    art = None
            if art is not None:
                now = time.monotonic()
                if now - last_draw >= args.refresh:
                    last_draw = now
                    try:
                        update_live(art, state, args)
                    except Exception as exc:  # never kill acquisition on a draw bug
                        print("[live] draw error: %s" % exc, flush=True)
                        art = None

            with state.lock:
                ok_now = state.ok
            if args.save_every > 0 and ok_now >= next_save:
                snap = state.snapshot()
                if snap is not None:
                    mag, peaks, snr, ok, total, _bad, _fail, _last = snap
                    try:
                        render_heatmap(heatmap_path, mag, peaks, snr,
                                       "openuwb_radar live", args)
                        print("[live] snapshot: %s (%d pulses)"
                              % (heatmap_path, ok), flush=True)
                    except Exception as exc:
                        print("[live] heatmap save failed: %s" % exc,
                              file=sys.stderr)
                next_save = ((ok_now // args.save_every) + 1) * args.save_every
            time.sleep(0.05)
    finally:
        stop_evt.set()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5.0)
        time.sleep(0.2)
        recv_stop.set()
        try:
            sock.close()
        except OSError:
            pass
        recv.join(timeout=2.0)

        exit_code = proc.returncode if proc.returncode is not None else 0

        snap = state.snapshot()
        if snap is not None:
            mag, peaks, snr, ok, total, bad, failed, _last = snap
            try:
                render_heatmap(heatmap_path, mag, peaks, snr,
                               "openuwb_radar live (final)", args)
                print("[live] saved heatmap: %s (%d pulses, %d taps)"
                      % (heatmap_path, ok, mag.shape[1]), flush=True)
            except Exception as exc:
                print("[live] final heatmap save failed: %s" % exc,
                      file=sys.stderr)
            if args.save_npz:
                npz_path = heatmap_path + ".npz"

                def _write_npz(tmp):
                    # Pass a file object: np.savez would otherwise append
                    # ".npz" to the atomic temp name and break os.replace.
                    with open(tmp, "wb") as fh:
                        np.savez_compressed(
                            fh, mag=mag, peak_taps=peaks,
                            peak_to_median_db=snr, pri_ms=args.pri_ms,
                            taps_per_m=M_PER_TAP)

                try:
                    _atomic_output(npz_path, _write_npz)
                    print("[live] saved matrix: %s" % npz_path, flush=True)
                except Exception as exc:
                    print("[live] npz save failed: %s" % exc, file=sys.stderr)
            if not args.no_summary:
                try:
                    render_summary(summary_path, mag, peaks, snr,
                                   "openuwb_radar live (final)", args)
                    print("[live] saved summary: %s" % summary_path, flush=True)
                except Exception as exc:
                    print("[live] summary save failed: %s" % exc, file=sys.stderr)
        else:
            print("[live] no valid CIR records received; nothing to plot",
                  file=sys.stderr)

        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)

        with state.lock:
            print("[live] records=%d ok=%d failed=%d bad=%d"
                  % (state.total, state.ok, state.failed, state.bad),
                  flush=True)

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
