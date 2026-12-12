#!/usr/bin/env python3
"""Check the offline decoder and continuous RX lock at 1250 MS/s."""
import argparse
from array import array
import csv
import hashlib
import json
import os
import re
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
        # A tight ROI exposes omission of the 65/48 FIR delay (~11 work samples).
        legacy = directory / "periodic_737.sc16"
        legacy_frame = (directory / "reference_737.sc16").read_bytes()
        with legacy.open("wb") as output:
            for slot in range(8):
                output.seek(4 * (200_000 + slot * 3_686_400))
                output.write(legacy_frame)
            output.truncate(4 * 8 * 3_686_400)
        narrow = subprocess.run(
            [args.live, "--replay", str(legacy), "--tone", "off", "--sync", "locked",
             "--sync-replay", "--locked-roi", "8", "--locked-pre-guard", "1300"],
            text=True, capture_output=True, check=True, timeout=20)
        assert "FINAL completed=8 fcs=8/8 " in narrow.stdout, narrow.stdout
        assert "LOCK_STATS final_state=locked" in narrow.stdout, narrow.stdout
        assert "guard=1300 residual=0 " in narrow.stdout, narrow.stdout

        periodic_capture = directory / "periodic.sc16"
        period = 6_250_000
        lead = 125_000
        # Reproduce the X420 air capture's large static SC16 DC component.
        dc_i, dc_q = -24, 16346
        dc = array("h", [dc_i, dc_q]).tobytes()
        frame = array("h")
        frame.frombytes(capture.read_bytes())
        for index in range(0, len(frame), 2):
            frame[index] = max(-32768, min(32767, frame[index] + dc_i))
            frame[index + 1] = max(-32768, min(32767, frame[index + 1] + dc_q))
        with periodic_capture.open("wb") as output:
            output.write(dc * lead)
            for _ in range(8):
                frame.tofile(output)
                output.write(dc * (period - len(frame) // 2))
        live = subprocess.run(
            [args.live, "--native-rate", "1250000000", "--replay", str(periodic_capture),
             "--tone", "off", "--sync", "locked", "--lock-observations", "3"],
            text=True, capture_output=True, check=True, timeout=20,
        )
        assert "STREAM_STARTED native_rate=1250000000" in live.stdout, live.stdout
        assert "LOCK_STATS final_state=locked" in live.stdout, live.stdout
        packets = [line for line in live.stdout.splitlines() if line.startswith("PACKET ")]
        def synced(policy):
            return subprocess.run([*live.args, "--sync-replay", "--ring-lease", policy],
                                  text=True, capture_output=True, check=True, timeout=20).stdout

        def signature(output):
            return sorted(tuple(re.findall(r" (time_ms|start|slot|residual|fcs|crc|status|cir\w*)=(\S+)", line))
                          for line in output.splitlines() if line.startswith("PACKET "))
        early, hold = signature(synced("early-copy")), signature(synced("hold"))
        assert len(early) == 8 and early == hold, (early, hold)
        locked = [line for line in packets if "path=target" in line]
        assert len(packets) == 8 and len(locked) == 7, live.stdout
        # SNR reporting: every PACKET carries snr_db; SUMMARY_PARTIAL/FINAL
        # aggregate the good packets only, finite and in a sane range.
        def kv(line, key):
            m = re.search(rf" {key}=(\S+)", line)
            return m.group(1) if m else None

        for line in locked:
            assert kv(line, "snr_db") is not None, line
        for head in ("SUMMARY_PARTIAL", "FINAL"):
            lines = [l for l in live.stdout.splitlines() if l.startswith(head + " ")]
            assert lines, (head, live.stdout)
            for line in lines:
                mean = kv(line, "snr_mean")
                assert mean is not None, line
                assert -20.0 <= float(mean) <= 60.0, line
                if head == "SUMMARY_PARTIAL":
                    assert kv(line, "snr_min") is not None, line
                    assert kv(line, "snr_max") is not None, line
        for line in locked:
            assert " fcs=1" in line, line
            residual = re.search(r" residual=(-?\d+)", line)
            # Integer timing estimates and the verification-period update can
            # move the prediction by two native samples between adjacent slots.
            assert residual and abs(int(residual[1])) <= 2, line
            slot = int(re.search(r" slot=(\d+)", line)[1])
            observed = int(re.search(r" start=(\d+)", line)[1])
            assert abs(observed - (lead + slot * period + start)) <= 3, line
        for flag, status in (("--stop-after-sfd", "SFD_ONLY"), ("--stop-after-cir", "CIR_ONLY")):
            partial = subprocess.run(
                [*live.args, "--sync-replay", "--lock-fcs", "off", flag, "on", "--rx-diagnostics"],
                text=True, capture_output=True, check=True, timeout=20)
            assert partial.stdout.count("status=" + status) == 8, partial.stdout
            lock = next(line for line in partial.stdout.splitlines() if line.startswith("LOCK_STATS "))
            assert "final_state=locked" in lock and kv(lock, "fcs_ok") == "0", lock
            assert kv(lock, "fcs_failed") == "0", lock
            assert "sfd_ok=8 lock_accepted=8 fcs_snr_valid=0" in partial.stderr, partial.stderr
        trace = directory / "async.csv"
        snapshot = subprocess.run([*live.args, "--acq-snapshot-ms", "15", "--rx-trace", str(trace)],
                                  text=True, capture_output=True, check=True, timeout=20)
        assert "LOCK_STATS final_state=locked" in snapshot.stdout, snapshot.stdout
        assert "idle_discarded_samples=" in snapshot.stdout, snapshot.stdout
        targets = [s for s in snapshot.stdout.splitlines() if "path=target" in s]
        assert targets and all(" fcs=1" in s for s in targets), snapshot.stdout
        with trace.open() as stream:
            idle = [(int(row["start_sample_abs"]), int(row["samples"]))
                    for row in csv.DictReader(stream)
                    if int(row["flags"]) & 16 and int(row["lock_state"]) == 2]
        assert idle, snapshot.stdout
        for line in targets:
            window = int(re.search(r" win=(\d+)", line)[1])
            assert all(not (pos <= window < pos+n) for pos, n in idle), line
            assert abs(int(re.search(r" residual=(-?\d+)", line)[1])) <= 2, line
        # --sync-replay without a file prevents opening hardware even if mode
        # selection regresses. Only continuous RX accepts locked window tone.
        for mode, error in (([], "not supported with --mode timed"),
                            (["--mode", "timed", "--timed-live-uhd"], "not supported with --mode timed"),
                            (["--mode", "continuous"], "--sync-replay requires --replay")):
            probe = subprocess.run(
                [args.live, *mode, "--sync-replay", "--tone-when-locked", "window",
                 "--native-rate", "1250000000"], text=True, capture_output=True, timeout=10)
            assert probe.returncode != 0 and error in probe.stderr, probe
        no_replay = subprocess.run([args.live, "--mode", "timed"],
                                   text=True, capture_output=True, timeout=10)
        assert no_replay.returncode != 0 and "STREAM_STARTED" not in no_replay.stdout
        for extra in (["--mode", "timed"], ["--sic", "auto"],
                      ["--timed-live-uhd"], ["--mode", "timed", "--timed-live-uhd"]):
            rejected = subprocess.run(
                [args.live, "--native-rate", "1250000000", "--replay", str(capture), *extra],
                text=True, capture_output=True, timeout=10,
            )
            assert rejected.returncode != 0 and "STREAM_STARTED" not in rejected.stdout, rejected


if __name__ == "__main__":
    main()
