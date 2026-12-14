# OpenUWB — 802.15.4a/z-Compatible UWB Software Baseband

English | [简体中文](docs/README.zh-CN.md)

> [!NOTE]
> **Work in Progress**: This project is under active early development. Interfaces, CLI options, and features are evolving rapidly; API stability is not guaranteed.

## Motivation & Vision

Most existing UWB research relies on dedicated commercial transceivers such as the DW1000 and DW3000. Because their baseband processing is fixed in hardware and closed firmware, researchers have very limited freedom to inspect or modify physical-layer waveforms, synchronization, channel estimation, interference cancellation, or protocol timing.

Our goal is to implement an open, software-defined UWB radio on modern wide-bandwidth SDRs (such as the USRP X410 and X420) while maintaining IEEE 802.15.4a/z compliance so that it can interoperate directly with commercial standard UWB devices (e.g., NXP, Qorvo, Apple).

We believe that bringing full SDR programmability together with commercial standard interoperability will unlock many new research opportunities across UWB communication, wireless sensing, ranging (TWR), and physical-layer signal processing.

## Live Hardware Experiment: X420 Demodulating DW3000

To evaluate OpenUWB's real-time `1250 MS/s` RX sensitivity and interoperability with commercial 802.15.4z hardware, we conducted an over-the-air TX-power attenuation sweep using a **USRP X420** receiving packets from a **Qorvo DW3000** (`2026-12-13`).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/X420.jpg" alt="USRP X420 Receiver" width="400" /><br />
      <sub><b>Receiver:</b> USRP X420 (1250 MS/s, 1000 MHz analog BW)</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/DW3000.jpg" alt="Qorvo DW3000 Transmitter" width="400" /><br />
      <sub><b>Transmitter:</b> Qorvo DW3000 (Ch 5, Code 10, SFD 4z, 6.8 Mbps)</sub>
    </td>
  </tr>
</table>

### Setup & Method

- **Receiver**: USRP X420 (`ch1`, `RX1`), sample rate **1250 MHz** (`1250 MS/s`), analog bandwidth **1000 MHz**, center frequency `6489.6 MHz`, RX gain `38 dB`, running `openuwb_rx` (`--taps wide --tone off --period-ms 2 --workers 2 --seconds 5`, ~2500 expected packets per 5 s run).
- **Transmitter**: Qorvo DW3000, **Channel 5** (`6489.6 MHz`), **Preamble Code 10**, **Preamble length 256 symbols**, **SFD 4z**, **PHR/Payload rate 6.8 Mbps**, **Payload length 128 bytes**, 2 ms packet period.
- **Method**: Place the DW3000 directly in front of the X420 at a distance of **2.3 m** (line-of-sight). Sweep the DW3000 TX power spectral density from **−31 dBm/MHz** (0 dB attenuation) down to **−61 dBm/MHz** (30 dB attenuation) in 3 dB coarse steps and 1 dB fine steps around the sensitivity cliff, and record real-time FCS success rate and working-domain SNR.

### Results Summary

| TX PSD (Nominal) | Target / LUT Attenuation | `lock_fcs` | `fcs_ok / completed` | FCS Rate (of completed) | FCS Rate (of ~2500) | Working-Domain `snr_mean` | Notes |
|---:|---:|:---:|---:|---:|---:|---:|---|
| −31 dBm/MHz | 0 dB (0.0 dB) | `on` | 2487 / 2488 | **100.0%** | 99.5% | +8.7 dB | `decode_failed=0` (1 trailing incomplete window) |
| −34 dBm/MHz | 3 dB (3.1 dB) | `on` | 2487 / 2488 | **100.0%** | 99.5% | +5.7 dB | `decode_failed=0` |
| −37 dBm/MHz | 6 dB (6.1 dB) | `on` | 2486 / 2487 | **100.0%** | 99.4% | +3.2 dB | `decode_failed=0` |
| −40 dBm/MHz | 9 dB (9.0 dB) | `on` | 2487 / 2488 | **100.0%** | 99.5% | −1.0 dB | `decode_failed=0` |
| −43 dBm/MHz | 12 dB (12.1 dB) | `on` | 2487 / 2488 | **100.0%** | 99.5% | −4.4 dB | `decode_failed=0` |
| −46 dBm/MHz | 15 dB (15.0 dB) | `on` | 2459 / 2460 | **100.0%** | 98.4% | −6.7 dB | `decode_failed=0` (3 initial gaps, then locked) |
| −49 dBm/MHz | 18 dB (18.2 dB) | `on` | 2488 / 2489 | **100.0%** | 99.5% | −11.1 dB | `decode_failed=0` |
| −52 dBm/MHz | 21 dB (21.3 dB) | `on` | 2488 / 2489 | **100.0%** | 99.5% | −14.4 dB | `decode_failed=0` |
| −53 dBm/MHz | 22 dB (22.0 dB) | `on` | 2485 / 2486 | **100.0%** | 99.4% | −14.3 dB | **Last 100% full-frame point** (`decode_failed=0`) |
| −54 dBm/MHz | 23 dB (23.3 dB) | `on` | 2479 / 2488 | **99.6%** | 99.2% | −16.1 dB | First decode failures (`decode_failed=8`) |
| −55 dBm/MHz | 24 dB (24.3 dB) | `on` | 2474 / 2488 | **99.4%** | 99.0% | −16.5 dB | `decode_failed=11` |
| −56 dBm/MHz | 25 dB (24.8 dB) | `on` | 2400 / 2488 | **96.5%** | 96.0% | −17.1 dB | Lock held (`reacquire=0`), `decode_failed=86` |
| −57 dBm/MHz | 26 dB (26.1 dB) | `off` (`on`) | 374 / 1997 *(124 / 732)* | **18.7%** *(16.9%)* | 15.0% *(5.0%)* | −18.8 dB *(biased)* | `--lock-fcs on` triggers lock collapse (`reacquire=34`); `off` recovers tracking |
| −58 dBm/MHz | 27 dB (27.2 dB) | `off` (`on`) | 466 / 2464 *(77 / 666)* | **18.9%** *(11.6%)* | 18.6% *(3.1%)* | −18.6 dB *(biased)* | `--lock-fcs off` stays locked (`reacquire=1`) |
| −59 dBm/MHz | 28 dB (27.7 dB) | `off` | 0 / 632 | **0.0%** | 0.0% | `nan` | Physical demodulation cliff (`reacquire=41`) |
| −61 dBm/MHz | 30 dB (30.4 dB) | `on` | 0 / 89 | **0.0%** | 0.0% | `nan` | Never locked (`lock_entries=0`) |

- **100% Reliable Demodulation up to −53 dBm/MHz**: Zero decode failures (`decode_failed=0`) from −31 dBm/MHz down to −53 dBm/MHz (22 dB actual attenuation), with **96.5%** FCS success still maintained at **−56 dBm/MHz** (24.8 dB actual attenuation).
- **Zero Sample Drops at 1250 MS/s**: Every 5 s live run and 50 ms / 1 s IQ capture completed with `rx_overflow=0` and `raw_drop_samples=0`.
- **Full Report (Chinese)**: [docs/performance/X420_DW3000不同发射功率衰减扫描实验报告_2026-12-13.md](docs/performance/X420_DW3000不同发射功率衰减扫描实验报告_2026-12-13.md).

## Quick Start (No Hardware Required)

OpenUWB builds and runs offline TX→RX loopback, file replay, and unit tests without a USRP or UHD installation.

### 1. Install Dependencies (Ubuntu 22.04 / Debian)

```sh
sudo apt-get update && sudo apt-get install -y \
  build-essential cmake ninja-build pkg-config \
  libboost-test-dev python3
```

*(Optional: install `libuhd-dev` / UHD if you want to build live USRP X410/X420 backends.)*

### 2. Build & Run Unit Tests (`ci-no-uhd` preset)

```sh
env -u LD_LIBRARY_PATH cmake --preset ci-no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset ci-no-uhd -j
env -u LD_LIBRARY_PATH ctest --preset ci-no-uhd --output-on-failure -j
```

### 3. Run an Offline TX → RX Loopback Demo

Generate a 737.28 MS/s SC16 waveform with `openuwb_tx` and demodulate it with `openuwb_rx`:

```sh
./build/ci-no-uhd/apps/openuwb_tx \
  --sink-file /tmp/openuwb_demo.sc16 \
  --rate 737280000 --code 10 --sync-reps 256 --sfd 4z2 \
  --psdu-hex 418801CAFEBABE112233445566 --pri-ms 5 --pulses 10 --arm-delay-s 0.002

./build/ci-no-uhd/apps/openuwb_rx \
  --replay /tmp/openuwb_demo.sc16 \
  --tone off --sync locked --cir full --fused on --taps eq16 --sic off \
  --print packets --summary 1
```

You can also build and test inside Docker using [docker/Dockerfile](docker/Dockerfile) (`docker build -f docker/Dockerfile -t openuwb .`).

## Architecture & Build Presets

OpenUWB is organized into unidirectional C++17 domain libraries (`include/openuwb/<domain>/`, `lib/<domain>/`). Layer-1A (`dsp`, `phy/hrp/{common,tx,rx}`, `sic`, `sensing`) is strictly pure (no file, environment, or thread/mutex I/O), `openuwb_radio` exposes symmetric HAL interfaces (`IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend`) with multi-USRP `RadioDeviceCapabilities` reporting (accepting any finite positive sample rate with strict hardware read-back), and `python3 tools/check_layer_boundaries.py` enforces the full DAG and namespace boundaries. See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the full DAG, public/internal header boundary, and Radio HAL extension guide.

```text
Layer 0   support
Layer 1A  support -> dsp -> phy_hrp -> { sic, sensing }
          (twr layer position reserved; prototype archived to archive/twr-prototype)
Layer 1B  support -> radio (only openuwb_radio links UHD, PRIVATE)
Layer 2   { support, radio } -> runtime_core
Layer 3   runtime_tx      <- { runtime_core, phy_hrp, dsp }
          runtime_rx      <- { runtime_core, phy_hrp, sic, sensing }
          runtime_sensing <- { runtime_rx, sensing }
```

| Preset | Purpose |
| --- | --- |
| `dev` | Daily development preset (experiments disabled, `ctest --preset fast` / `pr`) |
| `dev-rx` / `dev-tx` / `dev-radar` | Single-domain shared-library dev builds |
| `ci-no-uhd` | Hardware-free Release build (offline replay, loopback, all non-UHD QA) |
| `release-full` | Full Release build with AVX2/FMA kernels, experiments ON, and auto-detected UHD |
| `release-avx512` | Full Release build adding AVX-512 wide kernels on an AVX2/FMA baseline |
| `debug-scalar` | Debug build (`-Og -g`) with hand-written SIMD disabled |
| `asan` | `-O1` Debug build with AddressSanitizer + UndefinedBehaviorSanitizer |
| `tsan` | `-O1` Debug build with ThreadSanitizer |

## Development Timeline (Core Milestones)

- **2026-08 — Real-Time Demodulation & Commercial Interop**: Windowed `737.28 MS/s` capture + `65/48` polyphase resampling (`998.4 MS/s`), blind acquisition, periodic slot locking, and QM35825/DW1000 demodulation aligned with MATLAB references.
- **2026-09 ~ 2026-10 — X410 CIR Sensing, Dual-TX & Offline TWR Core**: Timed echo-CIR sensing on USRP X410 with DPDK and dual-TX synchronized interference; UHD-free SS/DS-TWR protocol FSM, ToF math (MATLAB oracle verified), and offline PHY loopback (hardware ranging pending).
- **2026-11 — Native C++17 Refactor (OpenUWB), SIC Integration & RX Pipeline Acceleration**: Dropped GNU Radio (archived under `archive/gnuradio-adapter`), introduced unidirectional `openuwb::*` domain libraries and Ninja+PCH builds; wired fail-open preamble/Ipatov SIC into `openuwb_rx`, unified Stage-1 Timing CIR accumulation, and added folded xcorr acquisition + on-demand fixed-tone cancellation (offline replay verified).
- **2026-12-05 ~ 2026-12-06 — Native TX/Radar Pipelines & Real-Time Sparse Synthesis**: Delivered native `openuwb_tx` and `openuwb_radar` (monostatic/bistatic) over unified `CirRecord`/UCR5 sinks, plus per-frame real-time TX sparse synthesis (65-phase L1D-tiled AVX2 kernels, fused SC16 quantization, prefix snapshots, `TxSlotPool`) (software loopback verified).
- **2026-12-07 — Pure Layer-1A Baseband & Unified Runtime Architecture**: Purified Layer-1A (`dsp`/`phy`/`sic`/`sensing`, zero I/O or internal threads), refactored `phy/hrp/tx` (3-stage API) and `phy/hrp/rx` (`DemodConfig`, pruned `detail/`), and unified `runtime/{core,rx,sensing,tx}` (`ContinuousRxEngine`, `ScheduledRxEngine`, `MonostaticRadarEngine`, `BistaticRadarEngine`, `TxEngine`, `BoundedSlotPool`) with automated DAG/CLI boundary gates (software/replay verified; hardware & MATLAB sample-by-sample validation pending).
- **2026-12-08 — Multi-USRP Radio Layer Refactor**: Added `RadioDeviceCapabilities` / `RadioDeviceModel` / `RadioTransportTuning`, decoupled `openuwb_radio` from X410-only rate whitelists (any positive rate with strict read-back), extracted private `UhdDeviceSession` & `UhdTxAsyncMonitor`, split Fake test backends into `.cc`, and added `[UHDNS]` static guards (software/no-UHD verified; live UHD compilation & hardware validation pending).
- **2026-12-09 — TWR Prototype Archived**: Moved the SS/DS-TWR prototype (116 files) to branch `archive/twr-prototype` (tag `archive/twr-prototype-2026-12`); `main` keeps only directory placeholders under `docs/twr/`, `include/openuwb/twr/` and `lib/twr/`, with the `twr` DAG layer position reserved for a future reimplementation.

## Repository Navigation

- Runtime assets (shipped resampler taps & preamble template): `data/` (installed to `share/openuwb/`)
- Unit/integration test fixtures: `testdata/` (optional large captures indexed in `testdata/MANIFEST.json`; manage via `python3 tools/fetch_datasets.py --list`)
- Contributing guide: [.github/CONTRIBUTING.md](.github/CONTRIBUTING.md)
- Changelog: [docs/CHANGELOG.md](docs/CHANGELOG.md)
- Containerized build: [docker/Dockerfile](docker/Dockerfile)
- Runtime architecture spec (Chinese): [docs/design/Runtime架构设计原理与开发规范.md](docs/design/Runtime架构设计原理与开发规范.md)
- Build & usage guide (Chinese): [docs/guides/原生UHD与C++构建使用说明.md](docs/guides/原生UHD与C++构建使用说明.md)
- Detailed development status (Chinese): [docs/开发状态.md](docs/开发状态.md)
- Documentation index: [docs/README.md](docs/README.md)
