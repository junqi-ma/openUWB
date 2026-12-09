# OpenUWB — 802.15.4a/z-Compatible UWB Software Baseband

English | [简体中文](docs/README.zh-CN.md)

> [!NOTE]
> **Work in Progress**: This project is under active early development. Interfaces, CLI options, and features are evolving rapidly; API stability is not guaranteed, and no performance benchmarks are listed here yet.

## Motivation & Vision

Most existing UWB research relies on dedicated commercial transceivers such as the DW1000 and DW3000. Because their baseband processing is fixed in hardware and closed firmware, researchers have very limited freedom to inspect or modify physical-layer waveforms, synchronization, channel estimation, interference cancellation, or protocol timing.

Our goal is to implement an open, software-defined UWB radio on modern wide-bandwidth SDRs (such as the USRP X410 and X420) while maintaining IEEE 802.15.4a/z compliance so that it can interoperate directly with commercial standard UWB devices (e.g., NXP, Qorvo, Apple).

We believe that bringing full SDR programmability together with commercial standard interoperability will unlock many new research opportunities across UWB communication, wireless sensing, ranging (TWR), and physical-layer signal processing.

## Quick Start (No Hardware Required)

OpenUWB builds and runs offline TX→RX loopback, file replay, and unit tests without a USRP or UHD installation.

### 1. Install Dependencies (Ubuntu 22.04 / Debian)

```sh
sudo apt-get update && sudo apt-get install -y \
  build-essential cmake ninja-build pkg-config \
  libvolk2-dev libboost-test-dev python3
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
