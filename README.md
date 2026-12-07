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

### 2. Build & Run Unit Tests (`no-uhd` preset)

```sh
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --preset no-uhd -L "core|rx_sic" -LE "heavy" --output-on-failure -j
```

### 3. Run an Offline TX → RX Loopback Demo

Generate a 737.28 MS/s SC16 waveform with `openuwb_tx` and demodulate it with `openuwb_rx`:

```sh
./build/no-uhd/apps/openuwb_tx \
  --sink-file /tmp/openuwb_demo.sc16 \
  --rate 737280000 --code 10 --sync-reps 256 --sfd 4z2 \
  --psdu-hex 418801CAFEBABE112233445566 --pri-ms 5 --pulses 10 --arm-delay-s 0.002

./build/no-uhd/apps/openuwb_rx \
  --replay /tmp/openuwb_demo.sc16 \
  --tone off --sync locked --cir full --fused on --taps eq16 --sic off \
  --print packets --summary 1
```

You can also build and test inside Docker using [docker/Dockerfile](docker/Dockerfile) (`docker build -f docker/Dockerfile -t openuwb .`).

## Architecture & Build Presets

OpenUWB is organized into unidirectional C++17 domain libraries (`include/openuwb/<domain>/`, `lib/<domain>/`). Layer-1A (`dsp`, `phy/hrp/{common,tx,rx}`, `sic`, `sensing`) is strictly pure (no file, environment, or thread/mutex I/O), `openuwb_radio` exposes symmetric HAL interfaces (`IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend`), and `python3 tools/check_layer_boundaries.py` enforces the full DAG and namespace boundaries. See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the full DAG, public/internal header boundary, and Radio HAL extension guide.

```text
Layer 0   support
Layer 1A  support -> dsp -> phy_hrp -> { sic, sensing }
          support -> twr_core -> twr_phy (+ phy_hrp, dsp)
Layer 1B  support -> radio (only openuwb_radio links UHD, PRIVATE)
Layer 2   { support, radio } -> runtime_core
Layer 3   runtime_tx      <- { runtime_core, phy_hrp, dsp }
          runtime_rx      <- { runtime_core, phy_hrp, sic, sensing }
          runtime_sensing <- { runtime_rx, sensing }
```

| Preset | Purpose |
| --- | --- |
| `no-uhd` | Hardware-free Release build (offline replay, loopback, all non-UHD QA) |
| `native-avx2` | Full Release build with AVX2/FMA kernels and auto-detected UHD |
| `native-avx512` | Release build adding AVX-512 wide kernels on an AVX2/FMA baseline |
| `dev-avx2` | Daily development preset (experiments disabled, fast `rx_sic` loop) |
| `dev-rx` / `dev-tx` / `dev-twr` / `dev-radar` | Single-domain shared-library dev builds |
| `scalar-debug` | Debug build with hand-written SIMD disabled |
| `asan-ubsan` | Debug build with AddressSanitizer + UndefinedBehaviorSanitizer |

## Development Timeline (Core Milestones)

- **2026-08 — Real-Time Demodulation, Commercial Interop & Windowed Resampling**
  - Established the windowed native-rate capture (`737.28 MS/s`) + per-window `65/48` polyphase resampling (`998.4 MS/s` working rate) architecture for blind acquisition, periodic slot locking, and decoding of real QM35825 and DW1000 captures.
  - Aligned HRP BPRF demodulation (preamble codes, SFD search, CFO compensation) with MATLAB references.
- **2026-09 — X410 Timed Echo CIR Sensing, Dual-TX Interference & DPDK**
  - Built timed echo-CIR sensing on USRP X410 (CG400/CG600) with per-repetition CIR output, runtime frequency sweep/hopping, and UHD DPDK support.
  - Implemented C++ dual-TX timed transmission (sensing + synchronized interference generation) with continuous multi-TX buffer scheduling.
- **2026-09 ~ 2026-10 — SS-TWR / DS-TWR Protocol Core & Offline Native PHY Loopback**
  - Delivered the UHD-free TWR configuration contract, ToF math library (verified against a MATLAB oracle), SS/DS-TWR protocol FSM, and offline native PHY loopback (hardware ToA/ranging is not yet implemented).
- **2026-11 (Mid) — Low-SNR Demodulation, SIMD Sparse Correlation & Unified SIC**
  - Enhanced low-SNR acquisition and decoding (folded sync, discrete SFD grid rescue, BPM soft decisions) and added AVX2 / AVX-512 sparse ternary correlation kernels.
  - Unified single-packet Successive Interference Cancellation (SIC: decode → CIR estimation → waveform reconstruction → cancellation) with the standard demodulation pipeline (runtime integration pending).
- **2026-11-20 — Native C++17 Refactor & Rename to OpenUWB (Phase 0–4)**
  - Removed the runtime dependency on GNU Radio (archived under `archive/gnuradio-adapter`) and promoted the native C++17 / UHD codebase to the repository root.
  - Renamed the project to **OpenUWB**, introducing the `openuwb` namespace, unidirectional domain libraries (`support → dsp → phy_hrp → {sic, sensing, twr_core}`, with `openuwb_radio` isolating UHD and `openuwb_runtime` assembling the pipeline), and unified `openuwb_*` applications.
- **2026-11-21 — `openuwb_rx` SIC Integration & Build System Overhaul**
  - Wired preamble/Ipatov SIC into `openuwb_rx` (`--sic`, fail-open, zero overhead when disabled) with empirical steady-state L1 vectorization and truncated-SFD rescue (offline replay verified).
  - Migrated all presets to Ninja with PCH, `ccache`/`mold` support, heavy-header implementation decoupling, and domain-scoped dev presets (`dev-rx`, `dev-tx`, `dev-twr`, `dev-radar`).
- **2026-11-24 — RX Frontend & Demodulation Pipeline Refactor (Offline Replay)**
  - Refactored the HRP demodulation stages: Stage-1 Timing (local `K=4` folded fast path and sparse anchor fitting), Stage-2 CFO (decoupled SIMD symbol sampler and complex ML estimator), and Stage-3 SFD (soft polarity, low-threshold search, and incremental derotation).
  - Added 250 MHz channel-selective `65/48` resampler filters (`--taps ch250_eq16/24/32/48`), a folded preamble cross-correlation acquisition frontend (`--acq-mode xcorr`), and whole-region AVX2 + opt-in locked-idle on-demand fixed-tone cancellation (`skip_samples` + `--tone-when-locked window`, paired with `--autocorr-when-locked suspend`), all validated via offline DW3000 file replay (live hardware validation pending).
- **2026-11-25 — Demodulation Fallback Cleanup & Unified Stage-1 Timing CIR Pipeline (Offline Replay)**
  - Cleaned up dead and redundant fallback branches across SFD, Payload, and Timing, and retired the shadow dense CFO grid after adding SFD physical consistency gating (`sync_before_sfd_ok`) and `TargetLockCore::Verify` reacquire recovery.
  - Unified Stage-1 Timing (`uwb_demod_timing.cc`) into a single 4-stage zero-allocation CIR accumulation pipeline (overlap-core `K_g=2` coherent folding, per-group normalized non-coherent CIR accumulation, SFO-safe progressive early exit, O(M) hard-sign boxcar leading-edge localization, and robust anchor fitting), verified via offline ABBA replay (live hardware and MATLAB sample-by-sample validation pending).
- **2026-12-05 ~ 2026-12-06 — Native TX / Radar Pipelines, Unified Sparse Synthesis Framework & Hardening (Software Loopback)**
  - Built native C++17 TX (`openuwb_tx` + `openuwb_tx_runtime`) and Radar (`openuwb_radar`, monostatic echo and bistatic RX) pipelines over unified complex CIR (`SyncCirCore` / `CirRecord`) and UCR4/UCR5/JSONL sinks, while enforcing strict unidirectional domain layering across `support`, `dsp`, `phy_hrp`, `sic`, `sensing`, `radio`, `tx_runtime`, and `runtime`.
  - Implemented per-frame real-time TX synthesis (`hrp::tx::encode_pulse_events()`, `hrp::tx::detail::SparseSynth` with 65-phase L1D-tiled AVX2 kernels, fused SC16 quantization, prefix snapshots, digital CFO NCO, dynamic frame sources, and preallocated `TxSlotPool` multi-worker scheduling), unified TX and discrete-CIR SIC on the split `phy/hrp/tx/detail/sparse_kernels` (TX real kernels) and `sic/sparse_complex_kernels` (complex CFO kernels), and landed core correctness fixes with targeted regression tests (all software/loopback verified; live USRP X410 hardware validation pending).
- **2026-12-07 — Unified Baseband/Runtime Refactor, Pure Layer-1A & Architectural Hardening (Software/Replay Verified)**
  - Consolidated continuous RX into `runtime::rx::ContinuousRxEngine` (shared by thin-shell `openuwb_rx` and `BistaticRadarEngine`), split `ScheduledRxEngine` (`Sc16WindowRingPool`) and TX frame sources (`frame_source_{static,stream,factory}.cc`), and unified SIC template generation in `openuwb_sic`.
  - Purified Layer-1A baseband (`dsp`/`phy`/`sic`/`sensing`): removed internal thread pools/mutexes from `RationalResamplerLmCore` and `PeriodicLockTracker` (moving `LockFeedbackQueue` to `runtime::rx`), eliminated baseband file/`getenv` I/O, structured `HrpDemodConfig` (`frame`/`timing`/`cfo`/`cir`/`decode` with orthogonal `CmfPathMode`/`CfoRefitMode`), and consolidated 20 legacy RX headers into `phy/hrp/rx/detail/stage_*.h` + `lib/phy/hrp/rx/stage_*.cc`.
  - Normalized namespaces (`support`, `dsp`, `hrp::{tx,rx,codec}`, `sic`, `sensing`, `radio`, `runtime::{tx,rx,sensing}`), symmetrically renamed `openuwb_radio` interfaces (`IRxStreamSource`/`ITxBurstSink`/`ITrxEchoBackend`), unified `#pragma once` guards, cleared PCH warnings, and upgraded `tools/check_layer_boundaries.py` to enforce the full DAG, Layer-1A purity, and detail-header isolation (bit-exact DSP kernels; software/replay verified, live hardware and MATLAB sample-by-sample validation pending).
- **2026-12-07 — PHY HRP TX Layer Refactor (Software Loopback)**
  - Split `phy/hrp/tx` into three orthogonal stages with a stable public API: `pulse.h` (pulse specs, geometry, FCS), `pulse_event.h` (sparse events), `modulator.h` (Stage A `encode_pulse_events`/`encode_split_pulse_events`/`encode_prefix_events` + Stage B `modulate_waveform`), and `waveform_synthesizer.h` (Stage C `synthesize`/`synthesize_split` over `SynthConfig`/`FrameSynthSpec` with `GainMode`, `PrefixSnapshot` and `SynthDiagnostics`). Added `ImpulseMode` to replace the old boolean unit-impulse switches, moved the TX real kernels to the private `phy/hrp/tx/detail/` headers, migrated the SIC complex CFO accumulators to `sic/sparse_complex_kernels.h`, and introduced `runtime::tx::TxFrameScheduleSpec` for the Layer-2 scheduling/RF overrides (`seq`, PRI, centre frequency). All DSP/encoding/quantization math stays bit-exact.

## Repository Navigation

- Runtime assets (shipped resampler taps & preamble template): `data/` (installed to `share/openuwb/`)
- Unit/integration test fixtures: `testdata/` (optional large captures indexed in `testdata/MANIFEST.json`; manage via `python3 tools/fetch_datasets.py --list`)
- Contributing guide: [.github/CONTRIBUTING.md](.github/CONTRIBUTING.md)
- Changelog: [docs/CHANGELOG.md](docs/CHANGELOG.md)
- Containerized build: [docker/Dockerfile](docker/Dockerfile)
- Build & usage guide (Chinese): [docs/原生UHD与C++构建使用说明.md](docs/原生UHD与C++构建使用说明.md)
- Detailed development status (Chinese): [docs/开发状态.md](docs/开发状态.md)
- Documentation index: [docs/README.md](docs/README.md)
