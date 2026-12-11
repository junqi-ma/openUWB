#!/usr/bin/env python3
"""Check the production offline entry point with a generated 1250 MS/s frame."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qa", required=True)
    parser.add_argument("--offline", required=True)
    parser.add_argument("--live", required=True)
    parser.add_argument("--assets", type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads((args.assets / "manifest.json").read_text())
    for name, metadata in manifest["files"].items():
        assert hashlib.sha256((args.assets / name).read_bytes()).hexdigest() == metadata["sha256"], name

    with tempfile.TemporaryDirectory(prefix="openuwb_1250_") as temporary:
        directory = Path(temporary)
        env = dict(os.environ, UWB_1250_FIXTURE_DIR=temporary)
        subprocess.run([args.qa, "--run_test=rx_1250/decodes_clean_frames"], env=env, check=True)
        capture = directory / "packet.sc16"
        start = int((directory / "starts.txt").read_text())
        for profile in ("-", "wide"):
            result = subprocess.run(
                [args.offline, "--native-rate", "1250000000", str(capture),
                 str(directory / "starts.txt"), str(directory / "sync.cf32"),
                 profile, "256", "4z2", str(start), str(capture.stat().st_size // 4), "off", "acquire"],
                text=True, capture_output=True, check=True,
            )
            packet = json.loads(result.stdout)
            assert packet["fcs"] == 1 and packet["length"] == 127, packet
            assert bytes.fromhex(packet["hex"]) == (directory / "wire.bin").read_bytes()
        for extra in ([], ["--replay", str(capture)]):
            live = subprocess.run(
                [args.live, "--native-rate", "1250000000", *extra], text=True, capture_output=True,
            )
            assert live.returncode != 0 and "STREAM_STARTED" not in live.stdout, live
            assert "uwb_dw3000_decode" in live.stderr, live


if __name__ == "__main__":
    main()
