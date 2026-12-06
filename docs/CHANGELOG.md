# Changelog

All notable changes to **OpenUWB** will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Open-source community files (`CONTRIBUTING.md`, `CHANGELOG.md`, `CODE_OF_CONDUCT.md`, `SECURITY.md`, GitHub issue/PR templates).
- Reproducible `Dockerfile`, `.dockerignore`, `pyproject.toml`, and GitHub Actions CI (`.github/workflows/ci.yml`).
- Project version `0.1.0`, `OpenUWBConfigVersion.cmake`, opt-in `-DUWB_ENABLE_WARNINGS=ON`, and `asan-ubsan` CMake preset.
- Out-of-tree `UWB_TESTDATA_DIR` resolution in QA tests.
- Separated shipped runtime assets (resampler taps and preamble template) into top-level `data/` (installed to `${CMAKE_INSTALL_DATADIR}/openuwb`).
- Added `testdata/MANIFEST.json` and `tools/fetch_datasets.py` for SHA-256-verified retrieval of optional large captures.
- Added `docs/ARCHITECTURE.md`, `include/openuwb/support/domain_config.h`, and automated DAG / UHD-isolation / legacy-compat verification (`tools/check_layer_boundaries.py`, registered as `openuwb_layer_boundaries` in CTest).

### Changed
- Excluded QA/internal-only headers (`twr_test_output.h`, `twr_fake_link.h`, `fake_burst_backend.h`, `fake_tx_backend.h`, `softchip_fir_diag.h`) from `include/openuwb` installation and added `openuwb::tx_runtime` + negative header checks to `run_native_install_consumer.sh`.
- Cleaned stale `INCLUDED_GNURADIO_UWB_` header guards in `include/openuwb/radio/`.

### Fixed
- Resolved cross-layer `tx -> runtime` header dependency by moving shared domain config types to `include/openuwb/support/domain_config.h`.
- `UwbSimd.cmake` no longer forces `-O3` on `Debug` builds (fixing `scalar-debug`).
- Removed hardcoded developer paths in `tools/rx/analyze_sfd_failed_preamble_corr.py` and `tools/rx/analyze_timing_failed.py`.

### Removed
- Removed obsolete forwarding headers `include/openuwb/runtime/echo_scheduler_core.h` and `include/openuwb/sensing/radar_meta_core.h`.
- Removed legacy `include/gnuradio/uwb/` forwarding headers, `find_package(uwb)` compatibility package (`uwbConfig.cmake`), `uwb_core`/`uwb_native` aggregate libraries, TWR target aliases, and legacy `apps/` binary symlinks.
- Slimmed repository working tree by removing raw experiment outputs (`docs/performance/data_*`, `analysis_outputs/`) and large unreferenced/duplicate captures from `testdata/`.

## [0.1.0] - 2026-12-06

### Added
- **Native C++17 / UHD Architecture**: Removed runtime GNU Radio dependency (archived on `archive/gnuradio-adapter`), introduced unidirectional domain libraries (`support`, `dsp`, `phy_hrp`, `sic`, `sensing`, `twr_core`, `radio`, `tx_runtime`, `runtime`), and unified `openuwb_*` applications.
- **HRP BPRF RX (`openuwb_rx`)**: Windowed 737.28 MS/s capture + `65/48` polyphase resampling to 998.4 MS/s, folded/xcorr acquisition, Stage-1 unified CIR timing, ML CFO estimation, soft-polarity SFD, BPM soft-decision payload decoding, fixed-tone cancellation, and fail-open preamble/Ipatov SIC (`--sic`). *(Offline replay & hardware captures verified; live hardware regression ongoing.)*
- **Real-Time TX (`openuwb_tx`)**: Per-frame real-time pulse-event synthesis (`TxSparseSynth` with 65-phase AVX2 kernels, SC16 quantization, digital CFO NCO, multi-worker `TxSlotPool`, and file/UHD sink backends). *(Verified via software TX→RX loopback; live X410 validation pending.)*
- **Monostatic & Bistatic Radar (`openuwb_radar`)**: Timed echo CIR sensing over unified `SyncCirCore` / `CirRecord` and UCR4/UCR5/JSONL sinks. *(Software/loopback verified; live X410 validation pending.)*
- **TWR Core & Native PHY Loopback**: UHD-free SS-TWR / DS-TWR FSM, ToF math library, and offline native PHY loopback demos (`openuwb_twr_fake_demo`, `openuwb_twr_native_phy_demo`). *(Offline simulation only; hardware ToA/ranging not yet implemented.)*
- **Build System**: Ninja presets (`native-avx2`, `native-avx512`, `no-uhd`, `scalar-debug`, `dev-avx2`, `dev-rx/tx/twr/radar`), PCH + `ccache` + `mold`/`lld` support, and `OpenUWB` CMake package export.
