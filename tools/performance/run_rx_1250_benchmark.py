#!/usr/bin/env python3
"""Run the 1250 MS/s paired benchmark and measure the captured clean frame NMSE."""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import platform
import statistics
import subprocess

import numpy as np
from scipy.signal import upfirdn


ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data"
TAPS = DATA / "resampler_1250_998p4"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def nmse(directory, taps_dir):
    def iq(name):
        v = np.fromfile(directory / name, dtype="<i2").astype(float)
        return (v[::2] + 1j * v[1::2]) / 32768

    def taps(path):
        return np.fromfile(path, dtype="<f4").astype(float)

    stage1 = taps(taps_dir / "stage1_4_5_eq16.f32")
    stage2 = taps(taps_dir / "stage2_624_625.f32")
    legacy = taps(DATA / "resampler_65_48/taps_realtime_eq16.txt")
    a = upfirdn(stage2, upfirdn(stage1, iq("packet.sc16"), 4, 5), 624, 625)
    b = upfirdn(legacy, iq("reference_737.sc16"), 65, 48)
    x = np.fromfile(directory / "reference_work.cf32", dtype="<c8")
    nfft = 1 << (max(len(x), len(a), len(b)) - 1).bit_length()
    f = np.fft.fftfreq(nfft, 1 / 998.4)
    mask = np.abs(f) <= 250
    target = np.fft.fft(x, nfft)[mask]
    delay_a = ((len(stage1) - 1) / 10 * 624 + (len(stage2) - 1) / 2) / 625
    delay_b = (len(legacy) - 1) / 96

    def error(y, delay):
        measured = np.fft.fft(y, nfft)[mask] * np.exp(2j * np.pi * f[mask] / 998.4 * delay)
        gain = np.vdot(target, measured) / np.vdot(target, target)
        ideal = gain * target
        return float(10 * np.log10(np.linalg.norm(measured - ideal)**2 / np.linalg.norm(ideal)**2))

    return {"737.28/eq16": error(b, delay_b), "1250/eq16": error(a, delay_a)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qa", type=Path, default=ROOT / "build/dev/tests/openuwb_test_runtime")
    parser.add_argument("--output", type=Path, default=ROOT / "build/rx-1250")
    parser.add_argument("--cpu", type=int, default=2)
    parser.add_argument("--taps-dir", type=Path, default=TAPS,
                        help="1250 filter directory, containing the three .f32 assets")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.pop("LD_LIBRARY_PATH", None)
    taps_dir = args.taps_dir.resolve()
    if taps_dir.name != TAPS.name or any(not (taps_dir / path.name).is_file()
                                        for path in TAPS.glob("*.f32")):
        parser.error(f"--taps-dir must be a complete {TAPS.name} directory")
    env["UWB_RESOURCE_DIR"] = str(taps_dir.parent)
    env["UWB_1250_FIXTURE_DIR"] = str(args.output.resolve())
    subprocess.run([args.qa, "--run_test=rx_1250/decodes_clean_frames"], env=env, check=True)
    result = subprocess.run(["taskset", "-c", str(args.cpu), args.qa, "--run_test=rx_1250/serial_abba"],
                            env=env, check=True, text=True, stdout=subprocess.PIPE)
    (args.output / "benchmark.log").write_text(result.stdout)
    measurements = defaultdict(list)
    components = defaultdict(list)
    for line in result.stdout.splitlines():
        if line.startswith("BENCH "):
            _, pair, profile, eager, total, resample, count = line.split()
            measurements[pair, profile, eager].append((float(total), float(resample), int(count)))
        if line.startswith("COMPONENT "):
            _, name, duration = line.split()
            components[name].append(float(duration))
    rows = []
    for (pair, profile, eager), values in measurements.items():
        total, resample, count = zip(*values)
        rows.append({
            "pair": pair, "profile": profile, "mode": "eager" if eager == "1" else "range",
            "mean_us": statistics.mean(total), "p95_us": float(np.percentile(total, 95)),
            "resample_mean_us": statistics.mean(resample),
            "resample_p95_us": float(np.percentile(resample, 95)),
            "materialized_samples": statistics.mean(count),
        })
    if len(rows) != 12:
        raise RuntimeError("incomplete serial ABBA results")
    metrics = {
        "head": subprocess.check_output(["git", "-C", ROOT, "rev-parse", "HEAD"], text=True).strip(),
        "cpu": next((line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
                     if line.startswith("model name")), platform.processor()),
        "affinity": args.cpu,
        "compiler": subprocess.check_output(["c++", "--version"], text=True).splitlines()[0],
        "fixture_seed": 1250,
        "fixture_sha256": {name: sha(args.output / name) for name in ("packet.sc16", "reference_737.sc16")},
        "taps_sha256": {path.name: sha(path) for path in sorted(taps_dir.glob("*.f32"))},
        "nmse_db": nmse(args.output, taps_dir),
        "measurements": rows,
        "standalone_component_mean_us": {name: statistics.mean(values[1:])
                                         for name, values in components.items()},
    }
    payload = json.dumps(metrics, indent=2)
    (args.output / "benchmark.json").write_text(payload + "\n")
    print(payload)


if __name__ == "__main__":
    main()
