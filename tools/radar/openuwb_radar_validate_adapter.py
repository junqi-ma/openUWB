#!/usr/bin/env python3
"""External adapter bridging tools/radar/x410_uwb_radar_validate.py to native openuwb_radar."""
import json
import os
import subprocess
import sys


def main() -> int:
    if len(sys.argv) < 2:
        sys.stderr.write("usage: openuwb_radar_validate_adapter.py <plan.json> [openuwb_radar]\n")
        return 2
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        plan = json.load(f)

    radar_bin = sys.argv[2] if len(sys.argv) >= 3 else os.environ.get("OPENUWB_RADAR_BIN", "openuwb_radar")
    cmd = [
        radar_bin,
        "--mode", "monostatic",
        "--native-rate", str(plan.get("rate_hz", 737280000.0)),
        "--freq", str(plan.get("frequency_hz", 6489.6e6)),
        "--code", str(plan.get("code_index", 9)),
        "--sync-reps", str(plan.get("sync_reps", 64)),
        "--pri-ms", str(float(plan.get("pri_s", 0.005)) * 1e3),
        "--pulses", str(plan.get("pulses", 1)),
        "--dry-run",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    sys.stdout.write(res.stdout)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
