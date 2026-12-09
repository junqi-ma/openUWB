# Contributing to OpenUWB

Thank you for your interest in contributing to **OpenUWB**! This guide covers the development setup, architecture conventions, and pull request checklist.

## Development Setup

### Prerequisites (Ubuntu 22.04 / Debian)

```sh
sudo apt-get update && sudo apt-get install -y \
  build-essential cmake ninja-build pkg-config \
  libvolk2-dev libboost-test-dev python3
```

Optional tools:
- **UHD (`libuhd-dev`)** — only required when building hardware USRP backends (`ENABLE_UHD_BACKEND=ON/AUTO`). Offline replay and loopback work with `no-uhd`.
- **`ccache` and `mold` / `lld`** — automatically detected by CMake for fast incremental builds.

### Build & Test Presets

Always run `cmake` / `ctest` with `env -u LD_LIBRARY_PATH` to avoid picking up stale system-installed libraries:

```sh
# Hardware-free build (recommended for most contributors & CI)
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --preset no-uhd -LE "heavy|legacy_diag" --output-on-failure -j
```

Other useful presets in `CMakePresets.json`:
- `dev-avx2` — Daily development with AVX2/FMA and experiments disabled (`-L rx_sic`).
- `scalar-debug` — Debug build with hand-written SIMD disabled for step-through debugging.
- `asan-ubsan` — Debug build with AddressSanitizer + UndefinedBehaviorSanitizer.
- `dev-rx`, `dev-tx`, `dev-radar` — Single-domain shared-library presets for fast edit/relink loops.

## Architecture & Coding Conventions

1. **C++17 & Formatting**: Follow `.clang-format` (4-space indentation, `clang-format` before submitting).
2. **Unidirectional Domain Layering**:
   ```text
   support -> dsp -> phy_hrp -> { sic, sensing } -> runtime
   (twr layer position reserved; prototype archived to archive/twr-prototype)
   radio -> dsp  (ONLY openuwb_radio may link UHD)
   tx_runtime -> { phy_hrp, dsp, radio }
   ```
   Do not introduce reverse `#include` or link dependencies across layers (checked by `tools/check_layer_boundaries.py` / `openuwb_layer_boundaries` in CTest; see [docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md)).
3. **Header/Source Separation**: Keep heavy non-template implementations in `lib/<domain>/*.cc`, not in `include/openuwb/`.
4. **SIMD Portability**: Never pass `-march=native` in CMake. Use `uwb_simd_apply()` and `cmake/Modules/UwbSimd.cmake` so AVX2/AVX-512/SCALAR builds remain consistent.
5. **Verification Honesty**: Clearly distinguish between **software/offline-replay verification** and **live hardware (USRP / DW3000 / QM35) verification**. Never claim hardware validation without actual hardware runs.

## Copyright & License Headers

OpenUWB is licensed under **GPL-3.0-or-later** (`LICENSE`).
- New original files must include:
  ```cpp
  // Copyright (c) 2026 OpenUWB Contributors
  // SPDX-License-Identifier: GPL-3.0-or-later
  ```
- Files derived from GNU Radio / Free Software Foundation must preserve their original FSF copyright notice and `SPDX-License-Identifier: GPL-3.0-or-later`.

## Pull Request Checklist

- [ ] Code formatted with `.clang-format`.
- [ ] `no-uhd` preset builds cleanly (ideally with `-DUWB_ENABLE_WARNINGS=ON`) and non-heavy CTest passes.
- [ ] `scalar-debug` or `asan-ubsan` checked for memory/UB safety when touching DSP/runtime/pointer code.
- [ ] No `-march=native` or hardcoded local machine paths added.
- [ ] PR description states whether changes were tested via offline replay/loopback or live hardware.
