# OpenUWB Architecture

OpenUWB is structured as a set of unidirectional C++17 domain libraries with strict header, link, and hardware-isolation boundaries.

## 1. Domain Library DAG

```mermaid
flowchart LR
    support["openuwb_support"] --> dsp["openuwb_dsp"]
    dsp --> phy_hrp["openuwb_phy_hrp"]
    phy_hrp --> sic["openuwb_sic"]
    phy_hrp --> sensing["openuwb_sensing"]
    support --> twr_core["openuwb_twr_core"]
    twr_core --> twr_phy["openuwb_twr_phy"]
    phy_hrp --> twr_phy
    dsp --> twr_phy
    support --> radio["openuwb_radio (+ PRIVATE UHD)"]
    radio --> rt_core["openuwb_runtime_core"]
    support --> rt_core
    rt_core --> rt_tx["openuwb_runtime_tx"]
    phy_hrp --> rt_tx
    dsp --> rt_tx
    rt_core --> rt_rx["openuwb_runtime_rx"]
    phy_hrp --> rt_rx
    sic --> rt_rx
    sensing --> rt_rx
    rt_rx --> rt_sensing["openuwb_runtime_sensing"]
    sensing --> rt_sensing
```

Key invariants (enforced in CTest/CI by [`tools/check_layer_boundaries.py`](../tools/check_layer_boundaries.py) via the `openuwb_layer_boundaries` test):
1. **Unidirectional DAG**: Lower layers never include or link higher layers. `openuwb_radio` depends only on `openuwb_support` (parallel to the DSP/PHY stack), `openuwb_twr_core` is decoupled from `openuwb_phy_hrp`, and shared domain configuration vocabulary lives in `<openuwb/support/domain_config.h>`.
2. **Symmetric Runtime Layers**: `openuwb_runtime_core` provides hardware-agnostic scheduling/planning over `openuwb_radio`, and task runtimes (`openuwb_runtime_tx`, `openuwb_runtime_rx`, `openuwb_runtime_sensing`) sit symmetrically above it.
3. **UHD Isolation**: `#include <uhd/...>` is only permitted inside `lib/radio/` (and the explicit UHD hardware QA `tests/unit/radio/qa_uwb_uhd_backend_device.cc`), and `UHD::UHD` is linked `PRIVATE` in `openuwb_radio`. All other domains, apps, and public headers remain UHD-free and build cleanly with `no-uhd`.
4. **No Legacy GNU Radio / PMT Dependencies**: Zero `#include <gnuradio/uwb/...>` or `#include <pmt/...>` references remain in the codebase.
5. **Compiled SIC/Sensing Domains**: `openuwb_sensing` is a regular `${UWB_LIBRARY_TYPE}` library (heavy bodies in `lib/sensing/*.cc`, not header-only). `openuwb_sic` is split by sub-domain (`common/`, `discrete/`, `parametric/`, `unified/`) with private headers under `lib/sic/internal/` and per-sub-domain directories. The gate enforces `[PURE]` (no file/env/thread I/O), `[SIMD]` (`UWB_SIMD_HAVE_AVX2` only in SIC/sensing — no runtime CPUID, function target attributes or bare `__AVX2__` gates) and `[INTERNAL]` (no leaking of the private `lib/{sic,sensing}/internal/` headers into `include/`, `apps/` or `tests/`).

## 2. Public vs. Internal/QA Header Boundary

Headers under `include/openuwb/` are installed to `<prefix>/include/openuwb/`, **except** QA-only and internal-diagnostic headers excluded in [`include/openuwb/CMakeLists.txt`](../include/openuwb/CMakeLists.txt):
- `twr/twr_test_output.h` (QA artifact path policy)
- `twr/twr_fake_link.h` (backing `openuwb_twr_fake_link`, which is not installed)
- `radio/fake_burst_backend.h` and `radio/fake_tx_backend.h` (test mocks)
- `phy/hrp/rx/softchip_fir_diag.h` (internal FIR diagnostic helper)

Downstream projects consume installed targets via `find_package(OpenUWB CONFIG REQUIRED)`:

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_uwb_app CXX)

find_package(OpenUWB CONFIG REQUIRED)
add_executable(my_uwb_app main.cc)
target_link_libraries(my_uwb_app PRIVATE openuwb::runtime_rx openuwb::phy_hrp)
# Or for TX-only / Radar consumers:
# target_link_libraries(my_tx_app PRIVATE openuwb::runtime_tx)
# target_link_libraries(my_radar_app PRIVATE openuwb::runtime_sensing openuwb::runtime_tx)
```

Installed consumers are verified in `tests/integration/install_consumer/run_native_install_consumer.sh`.

## 3. Radio HAL Extension Points

All hardware transport is abstracted behind three UHD-free C++ interfaces in `include/openuwb/radio/`:

| Interface | Header | Purpose | Existing Implementations |
| --- | --- | --- | --- |
| `openuwb::radio::IRxStreamSource` | [`rx_stream_source.h`](../include/openuwb/radio/rx_stream_source.h) | Continuous RX SC16 sample stream (`open`, `start_stream`, `read_samples`, `close`) | `UhdRxStreamSource`, `ReplayRxStreamSource`, `TimedReplaySc16Source`, `FixedToneCancelSc16Source` |
| `openuwb::radio::ITxBurstSink` | [`tx_burst_sink.h`](../include/openuwb/radio/tx_burst_sink.h) | Timed or untimed single/multi-channel SC16 TX bursts | `UhdTxBurstSink`, `FileTxBurstSink` |
| `openuwb::radio::ITrxEchoBackend` | [`trx_echo_backend.h`](../include/openuwb/radio/trx_echo_backend.h) | Synchronized RX-before-TX timed monostatic radar bursts | `UhdTrxEchoBackend`, `FakeTrxEchoBackend` |

To add a new SDR backend (e.g., SoapySDR, BladeRF, or a custom FPGA DMA driver):
1. Implement the relevant interface (`IRxStreamSource`, `ITxBurstSink`, or `ITrxEchoBackend`) inside `lib/radio/` using PIMPL so vendor SDK headers stay out of `include/openuwb/radio/`.
2. Gate any optional vendor SDK in `CMakeLists.txt` / `lib/radio/CMakeLists.txt` so `no-uhd` and offline replay remain buildable without the SDK.
3. No changes to `dsp/`, `phy/hrp/`, `sic/`, `sensing/`, or `runtime/` are required.

## 4. Runtime Assets vs. Test Fixtures

- **`data/`** (~152 KB): Production resampler filter coefficients (`resampler_65_48/`, `resampler_65_32/`, `resampler_tx/`) and the reference preamble template (`reference_preamble_code10_998p4.cf32`). Installed to `<prefix>/share/openuwb/` and resolved via `UWB_RESOURCE_DIR` or CMake compile definitions.
- **`testdata/`**: Unit and integration test fixtures. Optional large raw captures are indexed in [`testdata/MANIFEST.json`](../testdata/MANIFEST.json) and fetched on demand with [`tools/fetch_datasets.py`](../tools/fetch_datasets.py).
