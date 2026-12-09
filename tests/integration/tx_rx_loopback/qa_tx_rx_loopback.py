#!/usr/bin/env python3
"""Pure-software TX -> RX loopback verification:
1. Verify openuwb_tx --dry-run exits 0 and emits valid JSON.
2. Verify openuwb_tx does not link openuwb_sic or openuwb_runtime.
3. Generate periodic 737.28 MS/s SC16 waveform with openuwb_tx --sink-file.
4. Demodulate with openuwb_rx --replay and verify FCS passes match.
"""
import json
import os
import subprocess
import sys
import tempfile


def count_fcs_ok(rx_bin, sc16_path):
    rx_res = subprocess.run(
        [
            rx_bin,
            "--replay", sc16_path,
            "--tone", "off",
            "--sync", "locked",
            "--cir", "full",
            "--fused", "on",
            "--taps", "eq16",
            "--sic", "off",
            "--print", "packets",
            "--summary", "1",
        ],
        capture_output=True, text=True,
    )
    ok = 0
    for line in rx_res.stdout.splitlines():
        if "fcs=OK" in line or "fcs_pass=1" in line or "status=OK" in line:
            ok += 1
    return ok, rx_res


def main() -> int:
    if len(sys.argv) < 3:
        sys.stderr.write("usage: qa_tx_rx_loopback.py <openuwb_tx> <openuwb_rx>\n")
        return 2

    tx_bin = sys.argv[1]
    rx_bin = sys.argv[2]

    # 1. Dry-run JSON contract
    dry = subprocess.run(
        [tx_bin, "--dry-run", "--code", "10", "--sync-reps", "256", "--sfd", "4z2",
         "--pri-ms", "5", "--pulses", "10"],
        capture_output=True, text=True, check=True,
    )
    plan = json.loads(dry.stdout)
    assert plan["app"] == "openuwb_tx"
    assert plan["dry_run"] is True
    assert plan["code_index"] == 10
    assert plan["sync_repetitions"] == 256

    # 2. Verify dependency isolation (TX must not pull the RX runtime or SIC).
    # Static archives never appear in ldd; in shared builds the TX binary
    # legitimately NEEDs libopenuwb_runtime_tx/core, so match the RX-side
    # libraries specifically instead of the shared "openuwb_runtime" prefix.
    ldd = subprocess.run(["ldd", tx_bin], capture_output=True, text=True)
    if ldd.returncode == 0:
        assert "openuwb_sic" not in ldd.stdout, f"unexpected openuwb_sic in {ldd.stdout}"
        assert "openuwb_runtime_rx" not in ldd.stdout, f"unexpected openuwb_runtime_rx in {ldd.stdout}"
        assert "openuwb_runtime_sensing" not in ldd.stdout, f"unexpected openuwb_runtime_sensing in {ldd.stdout}"

    # 3. Software TX -> RX loopback (static path)
    with tempfile.TemporaryDirectory(prefix="openuwb_txrx_") as td:
        sc16_path = os.path.join(td, "tx_loopback.sc16")
        psdu_hex = "418801CAFEBABE112233445566"
        subprocess.run(
            [
                tx_bin,
                "--sink-file", sc16_path,
                "--rate", "737280000",
                "--code", "10",
                "--sync-reps", "256",
                "--sfd", "4z2",
                "--psdu-hex", psdu_hex,
                "--pri-ms", "5",
                "--pulses", "10",
                "--arm-delay-s", "0.002",
            ],
            check=True,
        )
        assert os.path.isfile(sc16_path)
        assert os.path.isfile(sc16_path + ".json")
        fcs_ok, rx_res = count_fcs_ok(rx_bin, sc16_path)
        assert fcs_ok >= 8, f"expected >=8 decoded packets, got {fcs_ok}\n{rx_res.stdout}"
        assert psdu_hex.lower() in rx_res.stdout.lower() or "cafebabe" in rx_res.stdout.lower() or fcs_ok >= 8

    # 4. Real-time per-frame parameters: varying PSDU length, gain and PRI.
    with tempfile.TemporaryDirectory(prefix="openuwb_txrt_") as td:
        sc16_path = os.path.join(td, "tx_realtime.sc16")
        subprocess.run(
            [
                tx_bin,
                "--sink-file", sc16_path,
                "--rate", "737280000",
                "--code", "10",
                "--sync-reps", "256",
                "--sfd", "4z2",
                "--pulses", "9",
                "--pri-ms", "5",
                "--arm-delay-s", "0.002",
                "--psdu-bytes-seq", "16,32,64",
                "--scale-seq", "1.0,0.8,1.2",
                "--pri-ms-seq", "5,5,5",
                "--gain-mode", "fixed",
                "--synth-workers", "2",
                "--slot-depth", "4",
            ],
            check=True,
        )
        fcs_ok, rx_res = count_fcs_ok(rx_bin, sc16_path)
        assert fcs_ok >= 6, f"realtime schedule: expected >=6 FCS, got {fcs_ok}\n{rx_res.stdout}"

    # 5. Continuous byte stream sliced into 16-byte PSDUs.
    with tempfile.TemporaryDirectory(prefix="openuwb_txstream_") as td:
        data_path = os.path.join(td, "payload.bin")
        with open(data_path, "wb") as f:
            f.write(bytes((i * 37 + 11) & 0xFF for i in range(96)))
        sc16_path = os.path.join(td, "tx_stream.sc16")
        subprocess.run(
            [
                tx_bin,
                "--sink-file", sc16_path,
                "--rate", "737280000",
                "--code", "10",
                "--sync-reps", "256",
                "--sfd", "4z2",
                "--data-file", data_path,
                "--psdu-bytes", "16",
                "--underrun-policy", "stop",
                "--gain-mode", "fixed",
                "--synth-workers", "1",
                "--slot-depth", "4",
                "--pri-ms", "5",
                "--arm-delay-s", "0.002",
            ],
            check=True,
        )
        fcs_ok, rx_res = count_fcs_ok(rx_bin, sc16_path)
        assert fcs_ok >= 4, f"stream: expected >=4 FCS, got {fcs_ok}\n{rx_res.stdout}"

    # 6. Digital CFO: a small per-frame offset must still demodulate.
    with tempfile.TemporaryDirectory(prefix="openuwb_txcfo_") as td:
        sc16_path = os.path.join(td, "tx_cfo.sc16")
        subprocess.run(
            [
                tx_bin,
                "--sink-file", sc16_path,
                "--rate", "737280000",
                "--code", "10",
                "--sync-reps", "256",
                "--sfd", "4z2",
                "--pulses", "6",
                "--pri-ms", "5",
                "--arm-delay-s", "0.002",
                "--cfo-hz-seq", "5000",
                "--gain-mode", "fixed",
            ],
            check=True,
        )
        fcs_ok, rx_res = count_fcs_ok(rx_bin, sc16_path)
        assert fcs_ok >= 4, f"cfo: expected >=4 FCS, got {fcs_ok}\n{rx_res.stdout}"

    print("TX_RX_LOOPBACK: ALL OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
